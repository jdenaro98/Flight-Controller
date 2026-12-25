//! Everything specific to how this board is wired: clocks, every pin, every
//! bus and DMA stream, and the interrupt priority plan. It matches
//! `hw/nucleo-f767zi/FlightController.ioc`; change both together.
//!
//! Nothing outside this module names a pin or a DMA stream. [`Board::new`]
//! consumes all of `embassy_stm32::Peripherals`, so drivers can only get
//! hardware from the [`Board`] it returns.
//!
//! | Function | Peripheral | Pins | Header | DMA |
//! |---|---|---|---|---|
//! | IMU (ICM-42688-P) SCK / MISO / MOSI | SPI1 | PA5 / PA6 / PB5 | D13 / D12 / **D22** | DMA2 S3 TX, S0 RX |
//! | IMU CS | GPIO out | PD14 | D10 | |
//! | IMU INT1 | EXTI15 | PD15 | D9 | |
//! | GPS (u-blox M10) TX / RX | USART2 | PD5 / PD6 | D53 / D52 | DMA1 S6 TX, S5 RX |
//! | GPS PPS | EXTI10 | PE10 | D40 | |
//! | Compass (QMC5883) + baro (BMP388) SCL / SDA | I2C1, 400 kHz | PB8 / PB9 | D15 / D14 | DMA1 S7 TX, S0 RX |
//! | Engineering link TX / RX (uplink, FW-2 WP4) | USART3 | PD8 / PD9 | ST-LINK VCP | DMA1 S3 TX, S1 RX |
//! | LEDs LD1 (green) / LD2 (blue) / LD3 (red) | GPIO out | PB0 / PB7 / PB14 | on board | |
//! | Watchdog | IWDG (LSI 32 kHz) | | | |
//! | Motors 1-4 (DShot600 to the 4-in-1 ESC) | TIM1 CH1-CH4 | PE9 / PE11 / PE13 / PE14 | D6 / D5 / D3 / D38 | DMA2 S5 (TIM1_UP burst) |
//! | RC receiver (ELRS, CRSF) TX / RX | USART6, 420000 baud | PG14 / PG9 | D1 / D0 | DMA2 S6 TX, S1 RX |
//!
//! Reserved for later (handed out unconfigured in [`Spare`]): TIM8 CH1-4 on
//! PC6-PC9 (motors 5-8),
//! UART4 PD1/PD0 (ground station), UART7 PE8/PE7 (VTX OSD), UART5 PC12/PD2
//! (ESC telemetry), ADC1 PA3/PC0 (battery), USB_OTG_FS PA11/PA12, SPI4
//! PE2/PE5/PE6 (spare bus), and DMA1 S2, S4 and DMA2 S2, S4, S7.
//!
//! The F7 has no DMAMUX: each request is wired to one or two fixed streams
//! (RM0410 Tables 27-28), so the streams above are not interchangeable the
//! way they were on the H723. The compiler rejects a stream that can't serve
//! a request. UART4 fits the free DMA1 S2 (RX) and S4 (TX); UART7 and UART5
//! share streams with the link and I2C1 and would need a reshuffle.
//!
//! The DShot loopback self-test (`examples/dshot_loopback.rs`) captures on
//! TIM2 CH1, PA0 (D32), with DMA1 S5 (the GPS RX stream: the example doesn't
//! run the GPS); the main firmware leaves TIM2 alone.
//!
//! Do not use: PA1, PA2, PC1, PC4, PC5, PG11, PG13 (Ethernet RMII), PA7 and
//! PB13 (Ethernet too while JP6 / JP7 are fitted; PA7 is also what D11 is
//! wired to on this board, which is why the IMU's MOSI moved to D22),
//! PC13 (user button), PA9/PA10 (USB VBUS/ID), PG6/PG7 (USB power switch and
//! overcurrent), PB3 (SWO), PH0/PH1 (HSE).

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, OutputType, Pull, Speed};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{self, Uart, UartRx, UartTx};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{bind_interrupts, dma, peripherals, Config, Peri, Peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

/// SPI1 clock for the ICM-42688-P (max 24 MHz). SPI1 runs from PCLK2 = 108 MHz
/// and the prescaler is a power of two: /4 = 27 MHz is over the limit, so /8 =
/// 13.5 MHz exactly. The DRIVE_CONFIG = 0x03 slew fix was bench-clean from
/// 0.5 to 16 MHz on the H723.
pub const IMU_SPI_HZ: u32 = 13_500_000;
/// u-blox M10 link. The WS-M181 ships at 115200 (bench 2026-10-30); `gps.rs`
/// finds whatever rate it's at and moves it here. NAV-PVT at 10 Hz is ~1 kB/s,
/// under 10 % of this.
pub const GPS_BAUD: u32 = 115_200;
pub const I2C1_HZ: u32 = 400_000;
/// ST-LINK virtual COM port. USART3 runs from PCLK1 = 54 MHz, and 54 MHz /
/// 2 Mbaud = 27 exactly, so no baud error. This board's ST-LINK is a V2-1,
/// not the H723's V3: confirm on the bench that its VCP keeps up at 2 Mbaud
/// (`fc-link` lost-byte count) before trusting the link budget. Raised from 921600 in FW-2 WP5: the 1 kHz `ActuatorCommand` stream
/// didn't fit (ICD-007 "Link budget"). `fc-link --baud` must match.
pub const LINK_BAUD: u32 = 2_000_000;
/// CRSF from the ELRS receiver on USART6 (PCLK2 = 108 MHz). 108 MHz / 420000
/// = 257.1, so BRR 257 and 0.06 % error.
pub const RC_BAUD: u32 = 420_000;
// RC_MAP (ICD-005 `rc.map`), MODE_SLOTS and NAV_SLOTS from radio.toml
// (build.rs). Change that file, not the driver, if the radio's channel order
// or switch layout differs. Moves to fc-params in M7.
include!(concat!(env!("OUT_DIR"), "/radio_config.rs"));
/// No channels frame for this long: `RcInput.valid` goes false (FW-2 "Done
/// when" item 4). ELRS sends channels at 50-500 Hz, so this is 5+ packets.
pub const RC_TIMEOUT_US: u64 = 100_000;

/// Interrupt priorities. The F767 has 4 priority bits; P0 is the highest.
/// Short ISRs that only capture a timestamp or wake a task sit above the
/// executors they wake, so a busy executor never delays them.
///
/// | Priority | Vector | Use |
/// |---|---|---|
/// | P0 | | Free |
/// | P1 | EXTI15_10 | IMU INT1 timestamp (PD15); GPS PPS (PE10) shares the vector |
/// | P2 | DMA1/DMA2 streams | Transfer complete, set via `Config::dma_interrupt_priority`. DMA2 S5 is the DShot burst (FW-2 WP2); TIM1 itself raises no interrupt |
/// | P3 | TIM8_BRK_TIM12 | embassy time driver (TIM12; TIM8's break IRQ shares the vector, unused) |
/// | P5 | CEC | IMU executor (`InterruptExecutor`): IMU task, control loop (FW-2 WP1) and motor output (WP2). CEC is otherwise unused |
/// | P7 | USART6, USART2, USART3, I2C1_EV, I2C1_ER | RC, GPS, engineering link (uplink RX, FW-2 WP4), compass, baro: low rate, must not jitter the IMU path |
/// | thread | | RC, GPS, mag, baro, telemetry, uplink, housekeeping tasks |
pub mod prio {
    use super::Priority;

    pub const IMU_INT: Priority = Priority::P1;
    pub const DMA: Priority = Priority::P2;
    pub const TIME_DRIVER: Priority = Priority::P3;
    pub const IMU_EXECUTOR: Priority = Priority::P5;
    pub const SLOW_IO: Priority = Priority::P7;
}

/// How the IMU chip sits on the board (ICD-005 `board.imu_rot`, `R_Brd_S`).
/// Enclosure mounting (2026-12-24): breakout flat, chip face up, the module's
/// X arrow pointing **backward** (to the enclosure's rear). The chip's x then
/// points back, y right and z up: FRD rotated 180° about x (chip face up),
/// then 180° about z (arrow backward). `Roll180Yaw180` (the same matrix as a
/// 180° pitch). The 2026-12-05 bench had the arrow forward (`Roll180`); the
/// enclosure tilt check read roll and pitch reversed with yaw right, which is
/// this 180° yaw. Confirm with the sign checks (`bench-flight-core.md` §3) and
/// change this, not the driver, if the breakout is mounted differently.
pub const IMU_ROT: fc_hal::Rotation = fc_hal::Rotation::Roll180Yaw180;
/// How the board sits in the airframe (ICD-005 `board.rot_b_brd`, `R_B_Brd`).
/// Moves to fc-params in M7.
pub const ROT_B_BRD: fc_hal::Rotation = fc_hal::Rotation::None;

/// How the compass sits relative to the body (ICD-005 `board.mag_rot`, `R_B_S`
/// for mag instance 0). The QMC5883L is on the GPS mast, so this is relative to
/// the body, not the board. Change this, not the driver, if the GPS module is
/// mounted differently.
///
/// Bench 2026-11-03 (WS-M181 flat, antenna up, arrow = nose): with the hard-iron
/// offset (~0.36 G in the chip's x-y plane) taken out using the north, east and
/// south headings, the horizontal field points along the chip's −x when the
/// arrow points north and turns the right way (no mirror) for east. The chip's
/// z already points down. So with the arrow to the nose the chip's x and y
/// point backward and left: yaw 180°.
///
/// Enclosure mounting (2026-12-24): WS-M181 flat, antenna up, arrow pointing
/// **backward** (to the enclosure's rear). That adds 180° of yaw, so the chip's
/// x and y now point forward and right: no rotation.
pub const MAG_ROT: fc_hal::Rotation = fc_hal::Rotation::None;

/// The vector the IMU executor runs on. Any vector whose peripheral is unused works.
pub const IMU_EXECUTOR_IRQ: interrupt::Interrupt = interrupt::CEC;

/// I2C1 as the board hands it out.
pub type I2c1 = I2c<'static, Async, i2c::Master>;
/// I2C1 behind an async mutex, so the compass (WP6) and the baro (WP6b) each
/// get their own [`I2c1Device`]. A transfer holds the lock until it finishes.
pub type I2c1Bus = Mutex<CriticalSectionRawMutex, I2c1>;
/// One device's handle on [`I2c1Bus`]; implements `embedded_hal_async::i2c::I2c`.
pub type I2c1Device = I2cDevice<'static, CriticalSectionRawMutex, I2c1>;

bind_interrupts!(pub struct Irqs {
    // The edge stamp first, while the IMU line's pending bit is still set.
    EXTI15_10 => crate::timing::ImuEdgeStamp, exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
    USART6 => usart::InterruptHandler<peripherals::USART6>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    USART3 => usart::InterruptHandler<peripherals::USART3>;
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    // DMA1: I2C1 RX S0, link RX S1, link TX S3, GPS RX S5, GPS TX S6, I2C1 TX S7.
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA1_STREAM6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_STREAM7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    // DMA2: IMU RX S0, RC RX S1, IMU TX S3, DShot S5, RC TX S6.
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA2_STREAM6 => dma::InterruptHandler<peripherals::DMA2_CH6>;
});

/// 216 MHz (the F767's maximum) from the 8 MHz clock the on-board ST-LINK
/// feeds into HSE (bypass mode). embassy turns on over-drive, which 216 MHz
/// needs, and sets the flash wait states.
///
/// | Clock | Rate | Feeds |
/// |---|---|---|
/// | SYSCLK, HCLK (CPU, `CYCCNT`) | 216 MHz | |
/// | PCLK1 (APB1, /4) | 54 MHz | USART2/3, I2C1 |
/// | APB1 timers (x2) | 108 MHz | TIM2, TIM12 (time driver) |
/// | PCLK2 (APB2, /2) | 108 MHz | SPI1, USART6 |
/// | APB2 timers (x2) | 216 MHz | TIM1 (DShot), TIM8 |
/// | PLL Q | 48 MHz | USB OTG FS (later) |
pub fn config() -> Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    config.rcc.pll_src = PllSource::HSE;
    config.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV4,   // 2 MHz PLL input (lowest jitter)
        mul: PllMul::MUL216,       // 432 MHz VCO
        divp: Some(PllPDiv::DIV2), // 216 MHz CPU
        divq: Some(PllQDiv::DIV9), // 48 MHz for USB
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1; // 216 MHz
    config.rcc.apb1_pre = APBPrescaler::DIV4; // 54 MHz (max 54)
    config.rcc.apb2_pre = APBPrescaler::DIV2; // 108 MHz (max 108)
    config.dma_interrupt_priority = prio::DMA;
    config
}

/// Apply the [`prio`] table to the vectors embassy doesn't set itself. Call
/// after [`Board::new`] and before starting the executors.
pub fn set_irq_priorities() {
    interrupt::EXTI15_10.set_priority(prio::IMU_INT);
    interrupt::TIM8_BRK_TIM12.set_priority(prio::TIME_DRIVER);
    interrupt::USART6.set_priority(prio::SLOW_IO);
    interrupt::USART2.set_priority(prio::SLOW_IO);
    interrupt::USART3.set_priority(prio::SLOW_IO);
    interrupt::I2C1_EV.set_priority(prio::SLOW_IO);
    interrupt::I2C1_ER.set_priority(prio::SLOW_IO);
}

pub struct Leds {
    pub green: Output<'static>,  // LD1, PB0
    /// LD2 is blue on this board (yellow on the H723). Same field name so the
    /// shared tasks don't change.
    pub yellow: Output<'static>, // LD2, PB7
    pub red: Output<'static>,    // LD3, PB14
}

/// ICM-42688-P on SPI1, software chip select, data-ready on INT1.
pub struct ImuBus {
    pub spi: Spi<'static, Async, spi::mode::Master>,
    pub cs: Output<'static>,
    pub int1: ExtiInput<'static, Async>,
}

/// u-blox M10 on USART2, with the optional PPS wire.
pub struct GpsPort {
    pub uart: Uart<'static, Async>,
    pub pps: ExtiInput<'static, Async>,
}

/// The four ESC outputs: TIM1 as a 600 kHz PWM (one period per DShot bit)
/// on CH1-CH4, and the DMA stream that feeds it. `motors.rs` drives it.
pub struct MotorPort {
    pub pwm: SimplePwm<'static, peripherals::TIM1>,
    pub dma: Peri<'static, peripherals::DMA2_CH5>,
}

/// Peripherals and pins reserved for later milestones, not yet configured.
#[allow(dead_code)] // drivers pick these up in FW-2 and later
#[allow(clippy::type_complexity)] // one tuple per future function, read once
pub struct Spare {
    pub motors_b: (
        Peri<'static, peripherals::TIM8>,
        Peri<'static, peripherals::PC6>,
        Peri<'static, peripherals::PC7>,
        Peri<'static, peripherals::PC8>,
        Peri<'static, peripherals::PC9>,
    ),
    pub gcs_radio: (
        Peri<'static, peripherals::UART4>,
        Peri<'static, peripherals::PD1>, // TX
        Peri<'static, peripherals::PD0>, // RX
    ),
    pub vtx_osd: (
        Peri<'static, peripherals::UART7>,
        Peri<'static, peripherals::PE8>, // TX
        Peri<'static, peripherals::PE7>, // RX
    ),
    pub esc_telemetry: (
        Peri<'static, peripherals::UART5>,
        Peri<'static, peripherals::PC12>, // TX
        Peri<'static, peripherals::PD2>,  // RX
    ),
    pub battery_adc: (
        Peri<'static, peripherals::ADC1>,
        Peri<'static, peripherals::PA3>, // voltage, INP15
        Peri<'static, peripherals::PC0>, // current, INP10
    ),
    pub usb: (
        Peri<'static, peripherals::USB_OTG_FS>,
        Peri<'static, peripherals::PA11>, // DM
        Peri<'static, peripherals::PA12>, // DP
    ),
    pub spi4: (
        Peri<'static, peripherals::SPI4>,
        Peri<'static, peripherals::PE2>, // SCK
        Peri<'static, peripherals::PE5>, // MISO
        Peri<'static, peripherals::PE6>, // MOSI
    ),
    pub dma: (
        Peri<'static, peripherals::DMA1_CH2>,
        Peri<'static, peripherals::DMA1_CH4>,
        Peri<'static, peripherals::DMA2_CH2>,
        Peri<'static, peripherals::DMA2_CH4>,
        Peri<'static, peripherals::DMA2_CH7>,
    ),
}

pub struct Board {
    pub leds: Leds,
    pub imu: ImuBus,
    pub gps: GpsPort,
    /// Shared by the QMC5883 compass (0x0D or 0x2C) and the BMP388 (0x76 or 0x77).
    /// Wrap it in an [`I2c1Bus`] to share it.
    pub i2c1: I2c1,
    /// Engineering link out over the ST-LINK VCP.
    pub link_tx: UartTx<'static, Async>,
    /// Engineering link in (PC → board commands, FW-2 WP4). `uplink.rs`
    /// turns it into a ring-buffered reader.
    pub link_rx: UartRx<'static, Async>,
    /// Independent watchdog, configured but not started; the control task
    /// starts and feeds it (`control.rs`).
    pub watchdog: IndependentWatchdog<'static, peripherals::IWDG>,
    pub motors: MotorPort,
    /// ELRS receiver on USART6 (CRSF). `rc.rs` drives it.
    pub rc: Uart<'static, Async>,
    /// The MCU's flash controller, for stored parameters (`params.rs`, M7).
    pub flash: Peri<'static, peripherals::FLASH>,
    pub spare: Spare,
}

impl Board {
    pub fn new(p: Peripherals) -> Self {
        let leds = Leds {
            green: Output::new(p.PB0, Level::Low, Speed::Low),
            yellow: Output::new(p.PB7, Level::Low, Speed::Low),
            red: Output::new(p.PB14, Level::Low, Speed::Low),
        };

        let mut imu_spi_cfg = spi::Config::default();
        imu_spi_cfg.frequency = Hertz(IMU_SPI_HZ);
        imu_spi_cfg.mode = spi::MODE_3; // ICM-42688 supports modes 0 and 3
        imu_spi_cfg.gpio_speed = Speed::VeryHigh;
        let imu = ImuBus {
            spi: Spi::new(
                p.SPI1,
                p.PA5,
                p.PB5,
                p.PA6,
                p.DMA2_CH3, // TX
                p.DMA2_CH0, // RX
                Irqs,
                imu_spi_cfg,
            ),
            cs: Output::new(p.PD14, Level::High, Speed::VeryHigh), // deselected
            // Pull-down keeps an unwired INT1 quiet; the ICM drives it push-pull.
            int1: ExtiInput::new(p.PD15, p.EXTI15, Pull::Down, Irqs),
        };

        let mut gps_cfg = usart::Config::default();
        gps_cfg.baudrate = GPS_BAUD;
        let gps = GpsPort {
            uart: Uart::new(
                p.USART2, p.PD6, p.PD5, p.DMA1_CH6, p.DMA1_CH5, Irqs, gps_cfg,
            )
            .unwrap(),
            pps: ExtiInput::new(p.PE10, p.EXTI10, Pull::Down, Irqs),
        };

        // The breakouts carry their own pull-ups; the internal ones are too
        // weak for 400 kHz anyway.
        let mut i2c_cfg = i2c::Config::default();
        i2c_cfg.frequency = Hertz(I2C1_HZ);
        i2c_cfg.scl_pullup = false;
        i2c_cfg.sda_pullup = false;
        // A stuck bus or missing device fails in ms instead of the 1 s default.
        i2c_cfg.timeout = embassy_time::Duration::from_millis(10);
        let i2c1 = I2c::new(p.I2C1, p.PB8, p.PB9, p.DMA1_CH7, p.DMA1_CH0, Irqs, i2c_cfg);

        let mut link_cfg = usart::Config::default();
        link_cfg.baudrate = LINK_BAUD;
        // The pull-up keeps RX idle if the ST-LINK leaves it floating.
        link_cfg.rx_pull = Pull::Up;
        let (link_tx, link_rx) = Uart::new(
            p.USART3, p.PD9, p.PD8, p.DMA1_CH3, p.DMA1_CH1, Irqs, link_cfg,
        )
        .unwrap()
        .split();

        let watchdog = IndependentWatchdog::new(p.IWDG, crate::control::WATCHDOG_TIMEOUT_US);

        // Push-pull, starting low; the motor task enables the channels at
        // compare 0, so the lines stay low until the first frame.
        let motors = MotorPort {
            pwm: SimplePwm::new(
                p.TIM1,
                Some(PwmPin::new(p.PE9, OutputType::PushPull)),
                Some(PwmPin::new(p.PE11, OutputType::PushPull)),
                Some(PwmPin::new(p.PE13, OutputType::PushPull)),
                Some(PwmPin::new(p.PE14, OutputType::PushPull)),
                Hertz(crate::motors::SPEED.bit_rate_hz()),
                CountingMode::EdgeAlignedUp,
            ),
            dma: p.DMA2_CH5,
        };

        // CRSF is 8N1, not inverted. The pull-up keeps an unplugged receiver's
        // line idle instead of floating into framing errors.
        let mut rc_cfg = usart::Config::default();
        rc_cfg.baudrate = RC_BAUD;
        rc_cfg.rx_pull = Pull::Up;
        // USART6 on D0 / D1, the same header pins USART1 used on the H723.
        let rc = Uart::new(p.USART6, p.PG9, p.PG14, p.DMA2_CH6, p.DMA2_CH1, Irqs, rc_cfg).unwrap();

        let spare = Spare {
            motors_b: (p.TIM8, p.PC6, p.PC7, p.PC8, p.PC9),
            gcs_radio: (p.UART4, p.PD1, p.PD0),
            vtx_osd: (p.UART7, p.PE8, p.PE7),
            esc_telemetry: (p.UART5, p.PC12, p.PD2),
            battery_adc: (p.ADC1, p.PA3, p.PC0),
            usb: (p.USB_OTG_FS, p.PA11, p.PA12),
            spi4: (p.SPI4, p.PE2, p.PE5, p.PE6),
            dma: (p.DMA1_CH2, p.DMA1_CH4, p.DMA2_CH2, p.DMA2_CH4, p.DMA2_CH7),
        };

        Self {
            leds,
            imu,
            gps,
            i2c1,
            link_tx,
            link_rx,
            watchdog,
            motors,
            rc,
            flash: p.FLASH,
            spare,
        }
    }
}
