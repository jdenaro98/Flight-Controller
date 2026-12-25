# Flight Controller

A from-scratch quadcopter flight controller. Flight software is written in Rust
(Embassy, no RTOS), control and estimation are designed and verified in
Simulink, and the hardware is meant to be swappable: the flight software never
knows which board or sensors it is running on.

Supported boards, both Cortex-M7:

| Board | Chip | Clock | Status |
|---|---|---|---|
| **NUCLEO-F767ZI** | STM32F767ZI | 216 MHz | Current bench board, all features |
| **NUCLEO-H723ZG** | STM32H723ZG | 520 MHz | Same firmware, but parameters and calibration are lost at reset (no storage yet). Not run on a board since 2026-11 |

The long-term target is a custom board, with one flight software release line
for both chip families.

## Layout

| Folder | What lives there |
|---|---|
| `docs/` | Roadmap, interface control documents (`icd/`), design decisions (`decisions/`) |
| `models/` | Simulink (see [models/README.md](models/README.md)): `plant/` (vehicle, motors, environment), `sensors/` (sensor models), `fsw/` (flight-software algorithms: estimator, later controllers and mixer), `lib/` and `common/` (shared functions and buses), `test-vectors/` (exported data the Rust tests replay) |
| `fsw/` | Rust flight software, one Cargo workspace |
| `fsw/crates/fc-msgs` | Message types from the ICDs, shared by everything |
| `fsw/crates/fc-platform` | Topic bus: drivers publish messages, the flight software, link and logger subscribe. Uses embassy but no chip |
| `fsw/crates/fc-frame` | Frame format of the engineering/HIL link (ICD-007): COBS, postcard, CRC-16 |
| `fsw/crates/fc-hal` | Sensor rotation type |
| `fsw/crates/fc-firmware` | The firmware every board runs: tasks, link, stored parameters, startup. What differs per chip family is in `src/chip/` |
| `fsw/crates/fc-core` | Estimation, control, mixing, modes. No hardware access; runs on a laptop |
| `fsw/crates/fc-drivers` | Sensor drivers on top of `embedded-hal`, portable across chips |
| `fsw/crates/fc-params` | Runtime parameters: airframe, sensor orientation, gains; their table and flash storage |
| `fsw/crates/fc-calib` | Sensor calibration: applying it on the board, finding it on the PC |
| `fsw/crates/fc-param-client` | PC side of the parameter link, for `fc-link`, `fc-hil` and later a configurator |
| `fsw/boards/<board>` | The only board-specific code: pins, clocks, memory layout, sensor mounting |
| `fsw/sil` | Software-in-the-loop harness: runs `fc-core` on the host against the models |
| `fsw/vectors` | Host-only reader for the Simulink back-to-back vectors in `models/test-vectors/`; the `fc-core` tests use it to check each Rust port against its model (vectors are gitignored: regenerate them in MATLAB, then `FC_VECTORS_REQUIRED=1 cargo test`) |
| `hw/<board>` | CubeMX `.ioc` used to plan pins and clocks. Code generation is not used |
| `tools/` | Ground-side tools. `tools/fc-link`: records the engineering link to CSV for MATLAB, and runs bench motor tests (`docs/bench-arming.md`) |

## Getting started

Versions, licenses and the full list of tools and dependencies are in
[`docs/toolchain.md`](docs/toolchain.md).

1. Install Rust: <https://rustup.rs>. The pinned toolchain and the
   `thumbv7em-none-eabihf` target install automatically from
   `fsw/rust-toolchain.toml`.
2. Install probe-rs for flashing and logs: <https://probe.rs/docs/getting-started/installation/>.
3. Host crates (build and test on your machine):
   ```sh
   cd fsw
   cargo test
   ```
4. Flash the Nucleo (plug in the ST-LINK USB port):
   ```sh
   cd fsw/boards/nucleo-f767zi   # or nucleo-h723zg
   cargo run --release
   ```
   The three user LEDs cycle, `NUCLEO-F767ZI up` (or `NUCLEO-H723ZG up`) prints in the terminal, then
   `imu: ICM-42688-P up` and, after a second of keeping the board still, the
   measured gyro bias. Once a second the IMU logs its health and timing
   (`imu: 1000 samples, 0 invalid, ...`) and a topic-bus check logs
   `imu topic: 1000 received, 0 missed`. Within a few seconds the GPS logs
   `gps: receiver heard at 115200 baud` and `gps: configured ...`, then every
   5 s its NAV-PVT count, fix type and satellites (indoors: ~50 NAV-PVT, no
   fix). The engineering link streams over the ST-LINK virtual COM port at 2 Mbaud.
5. Record the engineering link (leave step 4 running, or reset the board
   after stopping it; the link doesn't need the debugger):
   ```sh
   cd tools/fc-link
   cargo run --release -- --duration 600 --raw
   ```
   It finds the ST-LINK port by itself on macOS and Windows (on Linux pass
   `--port /dev/ttyACM0`; `--list` shows the ports), prints link health once a
   second and writes `imu.csv`, `gps.csv`, `link_status.csv`, ... to `logs/run-<time>/`.
   In MATLAB: `T = readtable("logs/run-.../imu.csv");`. The format is in
   [ICD-007](docs/icd/ICD-007-engineering-link.md).

## Toolchain

| Part | Tools |
|------|-------|
| Flight software (`fsw/`) | Rust via rustup (version pinned in `fsw/rust-toolchain.toml`), probe-rs for flashing |
| Models (`models/`) | MATLAB + Simulink R2026b. Optional: Simulink Coder (code generation check), Embedded Coder (ERT), Aerospace Toolbox (regenerating WMM/geoid constants). Details, build and test instructions in [models/README.md](models/README.md) |
| Pin planning (`hw/`) | STM32CubeMX (optional, planning only) |

## Using CubeMX

Open `hw/<board>/FlightController.ioc` to plan pin assignments or check the
clock tree, then copy those choices into `fsw/boards/<board>`. Don't press
"Generate Code"; if you do, `.gitignore` keeps the output out of git.
