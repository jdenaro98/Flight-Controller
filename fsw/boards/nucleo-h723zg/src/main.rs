//! NUCLEO-H723ZG firmware entry point. For now: bring up the clocks and blink
//! the three user LEDs, logging over the ST-LINK with defmt.

#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

/// 520 MHz from the 8 MHz clock the on-board ST-LINK feeds into HSE (bypass mode).
fn clock_config() -> Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4,  // 2 MHz PLL input
        mul: PllMul::MUL260,      // 520 MHz VCO
        divp: Some(PllDiv::DIV1), // 520 MHz CPU
        divq: Some(PllDiv::DIV4), // 130 MHz for SPI/UART kernel clocks
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2; // 260 MHz AXI/AHB
    config.rcc.apb1_pre = APBPrescaler::DIV2; // 130 MHz
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale0; // required above ~400 MHz
    config.rcc.supply_config = SupplyConfig::LDO; // matches the Nucleo's power wiring
    config
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());

    // Instruction and data caches: free speed. The D-cache matters later when
    // DMA buffers are added (they must live in non-cacheable memory).
    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    info!("NUCLEO-H723ZG up");

    let mut green = Output::new(p.PB0, Level::Low, Speed::Low); // LD1
    let mut yellow = Output::new(p.PE1, Level::Low, Speed::Low); // LD2
    let mut red = Output::new(p.PB14, Level::Low, Speed::Low); // LD3

    loop {
        for led in [&mut green, &mut yellow, &mut red] {
            led.set_high();
            Timer::after_millis(200).await;
            led.set_low();
        }
    }
}
