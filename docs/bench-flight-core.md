# Flight core on the bench, props off (FW-3 WP8)

**Props off for every step here.** Since FW-3 WP8 the motors get the Rust flight core's command (estimator → mode logic → position → attitude → rate → allocation), behind the FW-2 bench gate (`docs/bench-arming.md`): a motor turns only while **both** the gate (props-off ack, its own arm edge) and mode logic (its arming checks) are armed. A motor test from `fc-link` still takes over while it runs. Every gate disarm (switch, RC lost, 3 overruns, IMU timeout, link timeout during a test) still stops the motors at once, whatever the core says.

Parameters are the 7" quad-X placeholders (`fc-params` defaults) with the radio layout from `fsw/boards/nucleo-h723zg/radio.toml` (AETR, arm AUX1 ch5, mode AUX3 ch7: ANGLE / ANGLE / ACRO, nav AUX4 ch8: none / POS_HOLD / RTL). There's no battery voltage yet, so `BatteryStatus.valid` is false and the battery failsafes can't fire.

## Setup

As `docs/bench-arming.md`: ESC on a current-limited supply, ESC1-4 on PE9 / PE11 / PE13 / PE14, radio on, arm switch off, throttle low. Then:

```
cd fsw/boards/nucleo-h723zg && cargo run --release          # defmt log
cd tools/fc-link && cargo run --release -- --props-off -o logs/wp8-bench
```

New in the defmt log: `core: roll .. pitch .. yaw .. deg, att_valid .., mode .. armed .., checks 0x....` once a second, and `core: mode .. armed .. failsafe ..` on every mode change. `fc-link` shows `bench ARMED flight core` when the gate is armed and writes, besides the FW-2 files:

| File | Message | Rate |
|---|---|---|
| `state.csv` | `VehicleState`, plus `roll_deg`, `pitch_deg`, `yaw_deg` | ~98 Hz |
| `mode.csv`, `mode_logic.csv` | `FlightMode`, `ModeLogicStatus` | on change (≤ 100 Hz) and 10 Hz |
| `rate_ctrl.csv`, `att_ctrl.csv`, `pos_ctrl.csv`, `alloc_status.csv` | controller statuses | ~49 Hz |
| `home.csv` | `HomePosition` | on change and 1 Hz |

`actuator.csv` is now every 2nd command (~489 Hz), to keep the link under 65 % (ICD-007 "Link budget").

Reading `mode.csv`: `mode` 0 disarmed, 1 ACRO, 2 ANGLE, 3 ALT_HOLD, 4 POS_HOLD, 5 RTL, 6 LAND, 7 FAILSAFE, 8 AUTOTUNE; `failsafe_reason` 1 RC loss, 3 estimator. `mode_logic.csv` `arm_checks` (0 = ready): bit0 RC, bit1 throttle, bit2 attitude not valid, bit3 tilt/state, bit4 battery, bit5 requested mode unavailable, bit6 arm switch not seen low.

## 1. Size (no board needed)

```
cd fsw/boards/nucleo-h723zg && cargo build --release
llvm-size -A ../../target/thumbv7em-none-eabihf/release/nucleo-h723zg   # or: cargo size --release -- -A
```
Flash = `.vector_table + .text + .rodata + .data`, of 896 KB. AXI RAM = `.data + .bss + .uninit`, of 320 KB. The stack is in DTCM (128 KB).

## 2. Timing, 10 minutes, everything running

Board flat and still, RC on, GPS antenna connected, `fc-link` recording, gate disarmed (motors at DShot 0 do not change the loop's work: every stage runs every step either way). Run 10 min, then Ctrl-C `fc-link`.

| Check | Where | Pass (FW-3 "Done when" 4) |
|---|---|---|
| Overruns, missed steps, IMU timeouts | defmt `loop run:` line every 10 s; `loop_status.csv` `overruns`, `missed`, `imu_timeouts` | 0 |
| Worst step | `loop run: ... worst step` / `run_step_max_us` | ≤ 100 µs (half the 200 µs budget) |
| Per-stage worst | `loop:` line `stages max est .. ml .. pos .. att .. rate .. alloc` / `stage_max_us_*` | record them |
| INT1 → DShot | `loop:` line `edge->cmd max` / `latency_max_us` | ≤ 250 µs |
| CPU load | defmt `cpu: .. % busy, IMU executor .. %` | record it (worst) |
| Link | `fc-link` end summary: worst-second load, lost bytes, bad frames, `imu_missed`, `actuator_missed` | worst second ≤ 65 %, 0 lost bytes, 0 bad frames, 0 IMU misses |

Then do it again with the gate and mode logic armed in ANGLE and the throttle at ~30 % for a minute, to catch anything that only runs armed.

## 3. Attitude follows the board

Disarmed, watch the `core:` line or `state.csv`.

- Roll the board right (right side down): `roll` goes **positive**.
- Nose down: `pitch` goes **negative**.
- Rotate it clockwise seen from above (nose right): `yaw` **increases**.
- Back flat: roll and pitch return to ~0 within a few seconds.

Compass first: the readings have been wrong since FW-2 WP5 (y, z near 0). After moving the magnet, `fc-link`'s `mag ... |B|` should read ≈ 0.46 G and all three axes should change as you turn the board. No calibration until M7, so a constant heading offset is expected; the direction of the change is what's checked.

## 4. Arming through mode logic

Mode switch on ANGLE, nav switch low. For each, flip the arm switch off then on and read the `core:` line (`armed`, `checks`) and `bench:` line:

| Do | Expect |
|---|---|
| Throttle low, board flat, after `att_valid` is true | `bench: Armed`, `core: mode 2 armed true`. Motors idle-spin |
| Throttle up (> 5 %) | Gate refuses (`ArmRefusedThrottle`); core `checks` bit1 set; motors stay off |
| Board tilted > 30° (hold it) | Gate arms, core refuses: `checks` bit3 set, `armed false`, `bench ARMED flight core` with motors **off** (DShot 0) |
| Power-cycle with the arm switch **on**, then fc-link | Neither arms until the switch has been low (core bit6, gate needs an edge) |
| Arm, leave the throttle low | Core auto-disarms after 10 s on the ground (`disarm_preflight_s`), motors stop; gate still armed |

## 5. ANGLE sign check, per axis

Arm flat in ANGLE, throttle to ~30 % (at the bottom of the stick the mixer has no thrust to take torque from). Tilt by hand to ~15° and back within a few seconds: once mode logic decides it has taken off, the integrators run and wind up against a board that can't respond. Motor order from ICD-005: **1 front right CCW, 2 rear left CCW, 3 front left CW, 4 rear right CW**. Watch `actuator.csv` / the defmt `motors` line, and listen.

| Tilt | Low side | Should speed up |
|---|---|---|
| Roll right (right side down) | right | **1 and 4** |
| Roll left | left | **2 and 3** |
| Nose down | front | **1 and 3** |
| Nose up | rear | **2 and 4** |
| Rotate clockwise (nose right), yaw stick centred | (yaw) | the CW motors **3 and 4**, to push the nose back left |

The host test `fsw/crates/fc-core/tests/bench_signs.rs` runs these same five cases through the whole core (estimator to allocation, armed through mode logic) and passes, so on the board a wrong sign is a sign error in the mixer geometry or `MOTOR_MAP`, not in the controllers (they pass the vectors): check `fsw/boards/nucleo-h723zg/src/motors.rs` `MOTOR_MAP` against `docs/bench-arming.md`'s motor-order test first.

## 6. Stopping the motors

Armed in ANGLE, throttle ~30 %:

| Do | Expect |
|---|---|
| Arm switch off (kill) | Motors stop at once: `bench: DisarmedSwitch`, core `mode 0` |
| Radio off | Motors stop within 100 ms (gate `DisarmedRcLost`). Core: `mode 7 failsafe 1`, then disarm on the ground (2 s once it has "taken off", else 10 s) in `mode.csv` |
| Debugger halt (probe-rs / IDE pause) | Watchdog reset within 20 ms, outputs quiet |
| `cargo run -- motor-test`, then kill `fc-link` mid-test (close the terminal) | Test stops within 500 ms (`DisarmedLinkTimeout`) |

## Results

Record in `docs/timing-fw3.md` (sizes, the timing table, link numbers) and tick the WP8 checks in the FW-3 plan.
