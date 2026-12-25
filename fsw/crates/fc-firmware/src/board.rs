//! What a board hands to the shared firmware: its configured buses and ports
//! ([`Board`]) and its defaults ([`BoardConfig`]). The rates and interrupt
//! priorities here are the same on every board.

use crate::chip::{MotorDma, Watchdog};
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::usart::{Uart, UartRx, UartTx};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{peripherals, Peri};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use fc_hal::Rotation;

/// u-blox M10 link. The WS-M181 ships at 115200 (bench 2026-10-30); `gps.rs`
/// finds whatever rate it's at and moves it here. NAV-PVT at 10 Hz is ~1 kB/s,
/// under 10 % of this.
pub const GPS_BAUD: u32 = 115_200;
pub const I2C1_HZ: u32 = 400_000;
/// Engineering link. Raised from 921600 in FW-2 WP5: the 1 kHz
/// `ActuatorCommand` stream didn't fit (ICD-007 "Link budget").
/// `fc-link --baud` must match.
pub const LINK_BAUD: u32 = 2_000_000;
/// CRSF from the ELRS receiver.
pub const RC_BAUD: u32 = 420_000;
// RC_MAP (ICD-005 `rc.map`), MODE_SLOTS and NAV_SLOTS from radio.toml
// (build.rs), the defaults for a vehicle with nothing stored. Change that
// file, not the driver, if the radio's channel order or switch layout differs.
include!(concat!(env!("OUT_DIR"), "/radio_config.rs"));
/// No channels frame for this long: `RcInput.valid` goes false (FW-2 "Done
/// when" item 4). ELRS sends channels at 50-500 Hz, so this is 5+ packets.
pub const RC_TIMEOUT_US: u64 = 100_000;

/// Interrupt priorities. Both chips have 4 priority bits; P0 is the highest.
/// Short ISRs that only capture a timestamp or wake a task sit above the
/// executors they wake, so a busy executor never delays them. The board sets
/// them on its own vectors; this crate does CEC.
///
/// | Priority | Use |
/// |---|---|
/// | P0 | Free |
/// | P1 | The IMU's INT1 timestamp (GPS PPS may share the vector) |
/// | P2 | DMA streams: transfer complete, set via `Config::dma_interrupt_priority`. Includes the DShot burst (FW-2 WP2); TIM1 itself raises no interrupt |
/// | P3 | embassy time driver (TIM12) |
/// | P5 | CEC: the IMU executor (`InterruptExecutor`) with the IMU task, control loop (FW-2 WP1) and motor output (WP2). CEC is otherwise unused |
/// | P7 | RC, GPS, engineering link, compass, baro: low rate, must not jitter the IMU path |
/// | thread | RC, GPS, mag, baro, telemetry, uplink, housekeeping tasks |
pub mod prio {
    use embassy_stm32::interrupt::Priority;

    pub const IMU_INT: Priority = Priority::P1;
    pub const DMA: Priority = Priority::P2;
    pub const TIME_DRIVER: Priority = Priority::P3;
    pub const IMU_EXECUTOR: Priority = Priority::P5;
    pub const SLOW_IO: Priority = Priority::P7;
}

/// I2C1 as the board hands it out.
pub type I2c1 = I2c<'static, Async, i2c::Master>;
/// I2C1 behind an async mutex, so the compass (WP6) and the baro (WP6b) each
/// get their own [`I2c1Device`]. A transfer holds the lock until it finishes.
pub type I2c1Bus = Mutex<CriticalSectionRawMutex, I2c1>;
/// One device's handle on [`I2c1Bus`]; implements `embedded_hal_async::i2c::I2c`.
pub type I2c1Device = I2cDevice<'static, CriticalSectionRawMutex, I2c1>;

/// What a board sets that isn't a peripheral. Everything but the name is only
/// the default for a stored parameter (M7).
pub struct BoardConfig {
    /// For the boot log.
    pub name: &'static str,
    /// ICD-005 `board.rot_b_brd` (`R_B_Brd`): how the board sits in the airframe.
    pub rot_b_brd: Rotation,
    /// ICD-005 `board.imu_rot` (`R_Brd_S`): how the IMU chip sits on the board.
    pub imu_rot: Rotation,
    /// ICD-005 `board.mag_rot` (`R_B_S` for mag instance 0): how the compass
    /// sits relative to the body.
    pub mag_rot: Rotation,
    /// ICD-005 `esc.motor_map`: flight-core motor index → output (0 = TIM1
    /// CH1). Must be a permutation (`fc_drivers::dshot::motor_map_ok`).
    pub motor_map: [u8; crate::motors::OUTPUTS],
}

/// Three status LEDs. The names are the firmware's; the colours on the board
/// may differ.
pub struct Leds {
    pub green: Output<'static>,
    pub yellow: Output<'static>,
    pub red: Output<'static>,
}

/// ICM-42688-P, software chip select, data-ready on INT1.
pub struct ImuBus {
    pub spi: Spi<'static, Async, spi::mode::Master>,
    pub cs: Output<'static>,
    pub int1: ExtiInput<'static, Async>,
}

/// u-blox M10, with the optional PPS wire.
pub struct GpsPort {
    pub uart: Uart<'static, Async>,
    pub pps: ExtiInput<'static, Async>,
}

/// The four ESC outputs: TIM1 as a 600 kHz PWM (one period per DShot bit)
/// on CH1-CH4, and the DMA stream that feeds it. `motors.rs` drives it.
pub struct MotorPort {
    pub pwm: SimplePwm<'static, peripherals::TIM1>,
    pub dma: Peri<'static, MotorDma>,
}

/// The board's hardware, configured and ready for the tasks.
pub struct Board {
    pub leds: Leds,
    pub imu: ImuBus,
    pub gps: GpsPort,
    /// Shared by the QMC5883 compass (0x0D or 0x2C) and the BMP388 (0x76 or 0x77).
    /// Wrap it in an [`I2c1Bus`] to share it.
    pub i2c1: I2c1,
    /// Engineering link out.
    pub link_tx: UartTx<'static, Async>,
    /// Engineering link in (PC → board commands, FW-2 WP4). `uplink.rs`
    /// turns it into a ring-buffered reader.
    pub link_rx: UartRx<'static, Async>,
    /// Independent watchdog, configured but not started; the control task
    /// starts and feeds it (`control.rs`).
    pub watchdog: IndependentWatchdog<'static, Watchdog>,
    pub motors: MotorPort,
    /// ELRS receiver (CRSF). `rc.rs` drives it.
    pub rc: Uart<'static, Async>,
    /// The MCU's flash controller, for stored parameters (`params.rs`, M7).
    pub flash: Peri<'static, peripherals::FLASH>,
}
