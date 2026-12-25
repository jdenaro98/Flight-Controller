# Flight Controller

## One firmware, several boards

The firmware ships as one release line for both the STM32F7 and STM32H7, and
later for custom boards on either chip. All new code has to fit that:

- **Shared by default.** Tasks, the link, parameters and startup go in
  `fsw/crates/fc-firmware`; algorithms in `fc-core`, drivers in `fc-drivers`.
  Never copy them into a board folder.
- **Chip differences** (clock rate, DMA memory, reset flags, flash) go in
  `fsw/crates/fc-firmware/src/chip/`, with the same items in every module.
- **Board differences** (pins, buses, clock tree, memory layout, sensor
  mounting, motor order) go in `fsw/boards/<board>`.
- **Pick chip and board at compile time.** No run-time dispatch in the control
  path.
- **Build every board** before calling a change done, normal and HIL:
  `cargo build --release` and `cargo build --release --features hil` in each
  `fsw/boards/<board>`.
- **The F767 sets the time budget.** Its worst control step is about 96 µs of
  the 100 µs limit. After a change to the control step, measure again with
  `fc-hil fly` (`docs/bench-hil.md`).
- **Say what ran on hardware.** The H723 build has not run on a board since the
  shared crate, and can't save parameters yet (`chip/h723.rs`). Don't call an
  H723 feature tested until it has run on one.
