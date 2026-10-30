//! Bring-up tool: listen to the GPS on USART2 RX (PD6, GPS TX) at
//! several baud rates and log what arrives (byte count, hex, ASCII, NMEA/UBX
//! hints). PD5 (USART2 TX, to GPS RX) is left alone: listen only.
//!
//! Run from this folder: `cargo run --release --example gps_raw`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Input, Pull};
use embassy_stm32::pac;
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, UartRx};
use embassy_stm32::Config;
use embassy_time::{Duration, Instant, Timer};
use {defmt_rtt as _, panic_probe as _};

/// Same clock tree as the main firmware (520 MHz, APB1 = 130 MHz).
fn clock_config() -> Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL260,
        divp: Some(PllDiv::DIV1),
        divq: Some(PllDiv::DIV4),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.supply_config = SupplyConfig::LDO;
    config
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_stm32::init(clock_config());
    info!("gps_raw: USART2 RX = PD6 (GPS TX)");

    {
        let rx = Input::new(p.PD6.reborrow(), Pull::None);
        let mut high = 0u32;
        for _ in 0..1000 {
            if rx.is_high() {
                high += 1;
            }
        }
        info!("PD6 idle level (no pull): high in {=u32}/1000 samples (UART idle = high)", high);
    }

    loop {
        for baud in [115_200u32, 38_400, 9_600, 230_400] {
            let mut cfg = usart::Config::default();
            cfg.baudrate = baud;
            let _rx = UartRx::new_blocking(p.USART2.reborrow(), p.PD6.reborrow(), cfg).unwrap();
            let r = pac::USART2;

            let mut buf = [0u8; 200];
            let (mut n, mut total, mut errors) = (0usize, 0u32, 0u32);
            let (mut dollars, mut ubx) = (0u32, 0u32);
            let mut prev = 0u8;
            let end = Instant::now() + Duration::from_secs(3);
            while Instant::now() < end {
                let isr = r.isr().read();
                if isr.pe() || isr.fe() || isr.ne() || isr.ore() {
                    r.icr().write(|w| {
                        w.set_pe(true);
                        w.set_fe(true);
                        w.set_ne(true);
                        w.set_ore(true);
                    });
                    errors += 1;
                }
                if isr.rxne() {
                    let b = r.rdr().read().0 as u8;
                    total += 1;
                    if b == b'$' {
                        dollars += 1;
                    }
                    if prev == 0xB5 && b == 0x62 {
                        ubx += 1;
                    }
                    prev = b;
                    if n < buf.len() {
                        buf[n] = b;
                        n += 1;
                    }
                }
            }

            info!(
                "--- {=u32} baud: {=u32} bytes in 3 s, {=u32} framing/noise/overrun errors, {=u32} '$' (NMEA), {=u32} UBX sync ---",
                baud, total, errors, dollars, ubx
            );
            if n > 0 {
                info!("  hex: {=[u8]:02x}", buf[..n]);
                let mut txt = [b'.'; 200];
                for (t, &b) in txt.iter_mut().zip(buf[..n].iter()) {
                    if (0x20..0x7F).contains(&b) {
                        *t = b;
                    }
                }
                info!("  ascii: {=[u8]:a}", txt[..n]);
            } else {
                warn!("  nothing received");
            }
        }
        Timer::after_secs(1).await;
    }
}
