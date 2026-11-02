# Toolchains and dependencies

Everything needed to build, test and flash this project, with versions and
licenses, so a contributor can reproduce a build and check that nothing
conflicts with the project's `MIT OR Apache-2.0` license. Update this file in
the same change that adds or bumps a tool or a dependency.

## Tools

| Tool | Version tested | Used for | Install | License |
|---|---|---|---|---|
| Rust (rustup, `stable` channel) | rustc / cargo 1.99.1 | All flight software | <https://rustup.rs> | MIT OR Apache-2.0 |
| `thumbv7em-none-eabihf` target | matches rustc | Cortex-M7 firmware | Automatic from `fsw/rust-toolchain.toml` | MIT OR Apache-2.0 |
| `rustfmt`, `clippy` | matches rustc | Formatting, lints | Automatic from `fsw/rust-toolchain.toml` | MIT OR Apache-2.0 |
| `llvm-tools` (optional) | matches rustc | `llvm-size` / `llvm-nm` to check where sections landed | `rustup component add llvm-tools` | Apache-2.0 WITH LLVM-exception |
| probe-rs | 0.32.0 | Flashing over the Nucleo's ST-LINK, defmt logs (`cargo run`) | <https://probe.rs/docs/getting-started/installation/> | MIT OR Apache-2.0 |
| STM32CubeMX (optional) | | Planning pins and clocks in `hw/*/*.ioc`; no code generation | <https://www.st.com/stm32cubemx> | ST proprietary, free |
| MATLAB / Simulink | | Models in `models/` | MathWorks | Commercial |

`fsw/rust-toolchain.toml` follows the `stable` channel, so builds pick up new
Rust releases. The version above is the last one the firmware was built with.

## Firmware dependencies

Direct dependencies of the NUCLEO-H723ZG firmware (`fsw/boards/nucleo-h723zg`),
as locked in `fsw/Cargo.lock`:

| Crate | Version | Purpose | License |
|---|---|---|---|
| `embassy-stm32` | 0.6.0 | STM32 HAL: clocks, GPIO, SPI, UART, I2C, DMA, EXTI | MIT OR Apache-2.0 |
| `embassy-executor` | 0.10.0 | Async executors (thread mode and interrupt) | MIT OR Apache-2.0 |
| `embassy-time` | 0.5.1 | Timers and timestamps (1 MHz tick, TIM12) | MIT OR Apache-2.0 |
| `cortex-m` | 0.7.9 | Core peripherals: MPU, caches, NVIC | MIT OR Apache-2.0 |
| `cortex-m-rt` | 0.7.7 | Startup code and linker script (`link.x`) | MIT OR Apache-2.0 |
| `defmt` | 1.2.0 | Compact logging | MIT OR Apache-2.0 |
| `defmt-rtt` | 1.3.1 | Sends defmt logs over the debug probe | MIT OR Apache-2.0 |
| `panic-probe` | 1.0.0 | Panic handler that reports over the probe | MIT OR Apache-2.0 |
| `fc-msgs`, `fc-platform` | workspace | ICD message types and the topic bus (below) | MIT OR Apache-2.0 |

Including transitive dependencies, the firmware pulls in 102 crates. All of
them are under permissive licenses: MIT, Apache-2.0, Unlicense OR MIT, and one
with Unicode-3.0 data. To re-check after a change:

```sh
cd fsw
cargo metadata --format-version 1 --filter-platform thumbv7em-none-eabihf
```

## Host crate dependencies

These crates build for both the host and the firmware (all `no_std`):

| Crate | Used by | Version | Purpose | License |
|---|---|---|---|---|
| `serde` (no `std`, `derive`) | `fc-msgs` | 1.0.229 | Serialize/deserialize derives on every message | MIT OR Apache-2.0 |
| `postcard` (`experimental-derive` only) | `fc-msgs` | 1.1.3 | Compact wire format for the engineering and HIL links; `MaxSize` gives each message's worst-case encoded size | MIT OR Apache-2.0 |
| `defmt` (optional, `defmt` feature) | `fc-msgs` | 1.2.0 | `defmt::Format` on messages for target logging | MIT OR Apache-2.0 |
| `embassy-sync` | `fc-platform` | 0.8.0 | `Watch`, the latest-value channel under each topic | MIT OR Apache-2.0 |

Test-only: `postcard` with `use-std` (`fc-msgs`), `critical-section` with
`std` and `embassy-futures` 0.1.2 (`fc-platform`).

`fc-hal`, `fc-core`, `fc-drivers`, `fc-params` and `sil` have no external
dependencies yet. `fc-core` must stay free of embassy.
