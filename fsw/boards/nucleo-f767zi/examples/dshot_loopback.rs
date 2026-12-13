//! DShot loopback self-test (FW-2 WP2 step 4): checks the motor outputs
//! without a scope by reading them back on the board itself.
//!
//! **Unplug the ESC signal wires (or leave the ESC unpowered) for this test.**
//! It sends real throttle values, not motor stop.
//!
//! Wiring: one jumper from the motor output under test to PA0 (TIM2 CH1,
//! Zio CN10 pin 29, labelled D32). Motor outputs: M1 PE9 (D6, CN10 pin 4),
//! M2 PE11 (D5, CN10 pin 6), M3 PE13 (D3, CN10 pin 10), M4 PE14 (D38,
//! CN10 pin 28). Move the jumper to test each one; the log says which output
//! it sees, from the value that output sends.
//!
//! What it does, every 2 ms:
//! 1. arms a capture on PA0: TIM2 (32-bit, 108 MHz, ~9.3 ns per tick) stamps
//!    both edges, and DMA1 S5 copies 32 stamps into a buffer;
//! 2. sends one DShot600 frame on all four outputs the same way the firmware
//!    does (`SimplePwm::waveform_up_multi_channel`, TIM1_UP DMA burst on
//!    DMA2 S5, `fc_drivers::dshot::fill_burst`). Output k sends a value in
//!    100 + 500k .. 100 + 500k + 400, stepping each frame, with the
//!    telemetry bit alternating, so every bit sees both 0s and 1s;
//! 3. decodes the stamps (`fc_drivers::dshot::decode_edges`): bit period,
//!    high times of 0 and 1 bits, CRC, and the value against what was sent.
//!
//! Once a second it logs the output it sees, frames good/bad, and the timing
//! range against DShot600's nominal 1667 ns period, 625 ns / 1250 ns high.
//! A pass is CRC good, value as sent, period within 3 % and high times within
//! 10 % of nominal (`dshot::Tolerance::default()`).
//!
//! Run from this folder: `cargo run --release --example dshot_loopback`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::dma::{self, TransferOptions};
use embassy_stm32::gpio::{OutputType, Pull};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::input_capture::CapturePin;
use embassy_stm32::timer::low_level::{CountingMode, InputCaptureMode, InputTISelection, Timer};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::timer::{Ch1, Channel, Dma as TimerDma};
use embassy_stm32::{bind_interrupts, peripherals, Config};
use embassy_time::{with_timeout, Duration, Instant, Timer as Delay};
use fc_drivers::dshot::{self, Crc, Speed, Tolerance, BURST_LEN};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA1_STREAM5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
});

const SPEED: Speed = Speed::DShot600;
const OUTPUTS: usize = 4;
/// Rising + falling edge of each of the 16 bits.
const EDGES: usize = 2 * dshot::FRAME_BITS;

/// Same clock tree as the main firmware (216 MHz; TIM1 on APB2 counts at
/// 216 MHz, TIM2 on APB1 at 108 MHz).
fn clock_config() -> Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    config.rcc.pll_src = PllSource::HSE;
    config.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL216,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV9),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV4;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config
}

/// The value output `k` sends on frame `n`.
fn test_value(k: usize, n: u32) -> u16 {
    100 + 500 * k as u16 + (n.wrapping_mul(37) % 400) as u16
}

/// Which output a decoded value came from, if it is in one of the bands.
fn output_of(value: u16) -> Option<usize> {
    let v = value.checked_sub(100)?;
    let k = usize::from(v / 500);
    (k < OUTPUTS && v % 500 < 400).then_some(k)
}

#[derive(Default)]
struct Window {
    sent: u32,
    good: u32,
    no_edges: u32,
    partial: u32,
    decode_errors: u32,
    crc_bad: u32,
    timing_bad: u32,
    value_bad: u32,
    seen: [u32; OUTPUTS],
    period: (u32, u32),
    t0h: (u32, u32),
    t1h: (u32, u32),
}

fn widen(r: &mut (u32, u32), lo: u32, hi: u32) {
    if hi == 0 {
        return; // no bits of this kind in the frame
    }
    if r.1 == 0 {
        *r = (lo, hi);
    } else {
        *r = (r.0.min(lo), r.1.max(hi));
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    info!(
        "dshot_loopback: ESC signal wires must be unplugged. Jumper a motor output to PA0 (D32)."
    );

    // Output: exactly as board.rs sets up the motors.
    let mut pwm = SimplePwm::new(
        p.TIM1,
        Some(PwmPin::new(p.PE9, OutputType::PushPull)),
        Some(PwmPin::new(p.PE11, OutputType::PushPull)),
        Some(PwmPin::new(p.PE13, OutputType::PushPull)),
        Some(PwmPin::new(p.PE14, OutputType::PushPull)),
        Hertz(SPEED.bit_rate_hz()),
        CountingMode::EdgeAlignedUp,
    );
    for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
        let mut c = pwm.channel(ch);
        c.set_duty_cycle_fully_off();
        c.enable();
    }
    let mut out_dma = p.DMA2_CH5;
    let period = pwm.max_duty_cycle();
    let (zero, one) = dshot::bit_compare(period);

    // Capture: TIM2 CH1 on PA0, both edges, free-running 32-bit counter at
    // the full timer clock, a DMA request per capture.
    let _pin: CapturePin<'_, peripherals::TIM2, Ch1> = CapturePin::new(p.PA0, Pull::Down);
    let cap = Timer::new(p.TIM2);
    let tick_hz = cap.get_clock_frequency().0;
    cap.regs_gp32().psc().write_value(0);
    cap.regs_gp32().arr().write_value(u32::MAX);
    cap.set_input_ti_selection(Channel::Ch1, InputTISelection::Normal);
    cap.set_input_capture_mode(Channel::Ch1, InputCaptureMode::BothEdges);
    cap.enable_channel(Channel::Ch1, true);
    cap.set_cc_dma_enable_state(Channel::Ch1, true);
    cap.generate_update_event();
    cap.start();
    let ccr1 = cap.regs_gp32().ccr(0).as_ptr();
    let cap_dma = p.DMA1_CH5;
    let cap_req = <peripherals::DMA1_CH5 as TimerDma<peripherals::TIM2, Ch1>>::request(&cap_dma);
    let mut cap_ch = dma::Channel::new(cap_dma, Irqs);

    info!(
        "TIM1: {} counts/bit, high {}/{} counts for 0/1; TIM2 capture at {} Hz",
        period, zero, one, tick_hz
    );

    // Plain statics: this example leaves the D-cache off, and DMA2 reaches
    // AXI SRAM (where .bss is). Never the stack: it is in DTCM.
    let out_buf =
        cortex_m::singleton!(: [u16; BURST_LEN * OUTPUTS] = [0; BURST_LEN * OUTPUTS]).unwrap();
    let edges = cortex_m::singleton!(: [u32; EDGES] = [0; EDGES]).unwrap();

    let mut w = Window::default();
    let mut n = 0u32;
    let mut next_log = Instant::now() + Duration::from_secs(1);
    loop {
        n = n.wrapping_add(1);
        let telemetry = n.is_multiple_of(2);
        let values: [u16; OUTPUTS] = core::array::from_fn(|k| test_value(k, n));
        let frames = values.map(|v| dshot::frame(v, telemetry, Crc::Normal));
        dshot::fill_burst(&frames, zero, one, out_buf);

        // A capture left over from the last frame would be the first word
        // the DMA reads. Reading CCR1 clears the capture flag, but the TIM2
        // DMA request stays latched until a transfer serves it, so the last
        // frame's final edge would be read as soon as the stream starts.
        // Dropping CC1DE clears the pending request; it is set again once the
        // stream is armed.
        cap.set_cc_dma_enable_state(Channel::Ch1, false);
        // SAFETY: plain read of the capture register.
        let _ = unsafe { ccr1.read_volatile() };
        edges.fill(0);
        let mut capture =
            unsafe { cap_ch.read(cap_req, ccr1, &mut edges[..], TransferOptions::default()) };
        cap.set_cc_dma_enable_state(Channel::Ch1, true);

        pwm.waveform_up_multi_channel(
            out_dma.reborrow(),
            Irqs,
            Channel::Ch1,
            Channel::Ch4,
            &out_buf[..],
        )
        .await;
        w.sent += 1;

        // The frame is ~27 µs and the capture finishes with its last edge.
        let remaining = capture.get_remaining_transfers() as usize;
        let done = remaining == 0
            || with_timeout(Duration::from_micros(200), &mut capture)
                .await
                .is_ok();
        let got = EDGES - capture.get_remaining_transfers() as usize;
        drop(capture);

        if !done {
            if got == 0 {
                w.no_edges += 1;
            } else {
                w.partial += 1;
            }
        } else {
            match dshot::decode_edges(
                &edges[..],
                tick_hz,
                SPEED,
                Crc::Normal,
                Tolerance::default(),
            ) {
                Err(e) => {
                    w.decode_errors += 1;
                    if w.decode_errors == 1 {
                        warn!(
                            "decode error {}; first edge deltas (ticks) {} {} {} {}",
                            e,
                            edges[1].wrapping_sub(edges[0]),
                            edges[2].wrapping_sub(edges[1]),
                            edges[3].wrapping_sub(edges[2]),
                            edges[4].wrapping_sub(edges[3])
                        );
                    }
                }
                Ok(d) => {
                    widen(&mut w.period, d.period_min_ns, d.period_max_ns);
                    widen(&mut w.t0h, d.t0h_min_ns, d.t0h_max_ns);
                    widen(&mut w.t1h, d.t1h_min_ns, d.t1h_max_ns);
                    let k = output_of(d.fields.value);
                    if let Some(k) = k {
                        w.seen[k] += 1;
                    }
                    let value_ok = k.is_some_and(|k| d.fields.value == values[k])
                        && d.fields.telemetry == telemetry;
                    w.crc_bad += u32::from(!d.fields.crc_ok);
                    w.timing_bad += u32::from(!d.timing_ok);
                    w.value_bad += u32::from(!value_ok);
                    if d.ok() && value_ok {
                        w.good += 1;
                    } else if w.sent - w.good < 4 {
                        warn!(
                            "bad frame: sent {} tlm {}, got {:#06x} = value {} tlm {} crc_ok {} timing_ok {}",
                            values,
                            telemetry,
                            d.frame,
                            d.fields.value,
                            d.fields.telemetry,
                            d.fields.crc_ok,
                            d.timing_ok
                        );
                    }
                }
            }
        }

        if Instant::now() >= next_log {
            next_log += Duration::from_secs(1);
            report(&w);
            w = Window::default();
        }
        Delay::after_millis(2).await;
    }
}

fn report(w: &Window) {
    let seen = w
        .seen
        .iter()
        .enumerate()
        .max_by_key(|(_, c)| **c)
        .filter(|(_, c)| **c > 0)
        .map(|(k, _)| k + 1);
    let verdict = if w.sent > 0 && w.good == w.sent {
        "PASS"
    } else {
        "FAIL"
    };
    match seen {
        Some(m) => info!(
            "{}: PA0 sees motor {}: {}/{} frames good; period {}..{} ns (nominal 1667), T0H {}..{} ns (625), T1H {}..{} ns (1250)",
            verdict, m, w.good, w.sent, w.period.0, w.period.1, w.t0h.0, w.t0h.1, w.t1h.0, w.t1h.1
        ),
        None => warn!("FAIL: no frame decoded on PA0. Is the jumper on PA0 (D32) and a motor pin?"),
    }
    if w.good != w.sent {
        warn!(
            "  {} with no edges, {} partial, {} decode errors, {} CRC bad, {} timing bad, {} value bad",
            w.no_edges, w.partial, w.decode_errors, w.crc_bad, w.timing_bad, w.value_bad
        );
    }
}

// The board crate enables embassy-executor's `trace` feature for the CPU load
// measurement (`src/timing.rs`), so every binary must define the hooks. This
// example doesn't measure anything with them.
#[no_mangle]
fn _embassy_trace_poll_start(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_executor_idle(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_begin(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_ready_begin(_executor_id: u32, _task_id: u32) {}
