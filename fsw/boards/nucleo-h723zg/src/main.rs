//! NUCLEO-H723ZG firmware entry point. Pins, clocks and sensor mounting are in
//! `board.rs`; everything else is shared (`crates/fc-firmware`).

#![no_std]
#![no_main]

mod board;

use embassy_executor::Spawner;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(board::config());
    fc_firmware::log_reset_cause();
    // Nothing in `_spare` is configured yet: reserved for later milestones.
    let (board, _spare) = board::new(p);
    board::set_irq_priorities();
    fc_firmware::run(spawner, board, &board::CONFIG);
}
