# FW-3 timing results (WP8)

> **Draft.** Only the disarmed 10-minute run (section 2 of `bench-flight-core.md`) has been done. The armed repeat and bench checks 3-6 are TODO sections below.

Measured 2026-11-23 on the NUCLEO-H723ZG (520 MHz, D-cache on), firmware from `fw2-wp8` with the FW-3 WP8 patch staged (base `b5b8088`), built with `cargo build --release` and flashed with `probe-rs` 0.32.0. Running: the 1 kHz control loop with the whole Rust flight core (estimator → mode logic → position → attitude → rate → allocation) and the bench gate on the IMU executor, DShot600 on TIM1 CH1-4 after every step, GPS (10 Hz), QMC5883L (100 Hz), BMP388 (50 Hz), and the engineering link at 2 Mbaud carrying every `ImuSample`, every 2nd `ActuatorCommand` and the new flight-core telemetry.

Conditions, which differ from the procedure:
- **Radio off.** `RC lost` the whole run, so the CRSF parser was idle, and `RcInput` on the link carries the lost state only.
- **No GPS fix** (indoors, 0 satellites), so `pos_valid` stayed false.
- **Board not flat.** It sat at about 27° roll, 21° pitch (accel ≈ [3.4, -4.1, -8.2] m/s²). Mode logic reported `checks 0x0009` (bit0 RC, bit3 tilt) all run. That's expected and doesn't change the loop's work.
- **No ESC connected.** The gate was disarmed (no props-off ack), so every frame was DShot 0 into open pins. Every stage runs every step armed or not, so the timing holds.

`fc-link --duration 600` recorded 600.0 s (`tools/fc-link/logs/wp8-timing`). The defmt log covered 621 s (`tools/fc-link/logs/wp8-defmt.log`). Both are gitignored.

## Size

`llvm-size -A target/thumbv7em-none-eabihf/release/nucleo-h723zg`:

| Section | Bytes |
|---|---|
| `.vector_table` | 716 |
| `.text` | 225,392 |
| `.rodata` | 15,272 |
| `.data` | 2,056 |
| `.bss` | 17,048 |
| **Flash** (vector + text + rodata + data) | **243,436 (237.7 KiB of 896 KiB, 26.5 %)** |
| **AXI RAM** (data + bss) | **19,104 (18.7 KiB of 320 KiB, 5.8 %)** |

## Results against the FW-3 "Done when" list (disarmed, 10 min)

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Control steps missed | 0 (Done when 4) | 0 in 597,761 steps | ✓ |
| Overruns (step > 200 µs budget) | 0 | 0 | ✓ |
| IMU timeouts | 0 | 0 | ✓ |
| IMU samples lost | 0 | `fc-link`: 0 `t_us` gaps, 0 board-missed in 592,779 samples | ✓ |
| Worst control step (loop wake → command published) | ≤ 100 µs (half the budget) | 54.2 µs. Steady state (after 8 s) 47.7 µs. Mean 27.5 µs | ✓ |
| IMU INT1 edge → DShot (`edge->cmd max`) | ≤ 250 µs | worst 137.3 µs. Steady state worst 132.7 µs. Mean of per-second maxes 129.5 µs | ✓ |
| Worst time per stage (worst of any second) | record | est 33.8, ml 19.5, pos 8.5, att 1.5, rate 2.5, alloc 1.8 µs | |
| Worst time per stage, steady state (after 8 s) | record | est 21.3 µs, others as above | |
| Loop rate | | 979.9 Hz mean, 978.3 Hz slowest second (ICM clock, see `timing-fw1.md`). 935.9 Hz in the first second (IMU init) | |
| CPU load, everything | record | 8.70 % (worst second 8.74 %) | |
| CPU load, IMU executor | record | 5.68 % (worst second 5.71 %) | |
| `ActuatorCommand` on the link | | 296,389 sent (every 2nd, ~494/s), 0 `actuator_missed` | ✓ |
| Link load at 2 Mbaud | ≤ 65 % (ICD-007) | mean 50.6 %, worst second 51.2 %. 0 lost bytes, 0 bad frames, 0 overflows, 0 bad payloads, 0 ICD mismatches, 0 unknown IDs | ✓ |

Against FW-2 (`timing-fw2.md`), the flight core takes the mean step from 1.9 to 27.5 µs, the CPU from 5.5 to 8.7 %, and edge → DShot from ~87 µs mean to ~130 µs worst. The estimator and mode logic are most of the step. The link went slightly down (52.5 → 50.6 %) because halving the actuator stream more than pays for the new telemetry.

### Frames per message type (600 s)

| Message | Frames | ≈ rate |
|---|---|---|
| `ImuSample` | 592,779 | 988/s |
| `ActuatorCommand` | 296,389 | 494/s |
| `MagSample` | 59,356 | 99/s |
| `VehicleState` | 59,277 | 99/s |
| `BaroSample` | 30,032 | 50/s |
| `RateCtrlStatus`, `AttCtrlStatus`, `PosCtrlStatus`, `AllocationStatus` | 29,639 each | 49/s |
| `RcInput` | 6,046 | 10/s |
| `FlightMode`, `ModeLogicStatus` | 6,023 each | 10/s |
| `BenchStatus` | 6,022 | 10/s |
| `GpsFix` | 5,999 | 10/s |
| `HomePosition`, `LinkStatus`, `LoopStatus` | 605 each | 1/s |

## Notes

- **The worst step, worst estimator stage and worst latency are all in the second ending at 7.0 s**, when the estimator came up after the IMU bias period (`att_valid` went true at 7.1 s). From 8 s on, the worst step was 47.7 µs and the estimator's worst was 21.3 µs. Before that the step was ~3 µs (the core waits on `att_valid`), and edge → DShot ~88 µs, as in FW-2.
- **1 dt reject**, already counted in the first `LoopStatus` (board time 6.0 s) and none after. Most likely the very first step, which has no previous sample to measure dt from. Not checked further.
- **Mag: two `no data from the QMC5883L, configuring again`**, at 254.05 s and 495.12 s. Each was back 10 ms later, with 4 stale samples, 0 I2C errors and no effect on the loop. FW-2 saw one in 10 min. Worth watching.
- **Compass reads on three axes again**: field ≈ [0.31, 0.18-0.22, -0.37-0.39] G, |B| 0.51-0.54 G (bring-up read ≈ 0.465 G). The FW-2 "y, z near 0" problem looks fixed, but the bench check in section 3 (all three axes change as the board turns) hasn't been done yet.
- Reset cause at boot: software (the probe). No watchdog reset.

## TODO: armed repeat (radio on, ESC on, props off)

Not done yet. Per `bench-flight-core.md` section 2: gate and mode logic armed in ANGLE, throttle ~30 %, 1 minute, `fc-link` recording.

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Missed / overruns / IMU timeouts | 0 | TODO | |
| Worst step | ≤ 100 µs | TODO | |
| Per-stage worst | record | TODO | |
| Edge → DShot | ≤ 250 µs | TODO | |
| CPU load | record | TODO | |
| Link worst second, lost bytes, bad frames, IMU / actuator missed | ≤ 65 %, 0, 0, 0 | TODO | |
| RC (frames/s, LQ, CRC drops) | | TODO | |

## TODO: bench checks 3-6 (`bench-flight-core.md`)

- [ ] **3. Attitude follows the board.** Roll right gives +roll, nose down gives −pitch, clockwise gives +yaw, and roll and pitch return to ~0 when flat. Compass |B| ≈ 0.46 G, all three axes change.
- [ ] **4. Arming through mode logic.** Arms flat with low throttle. Refuses throttle > 5 % (bit1) and tilt > 30° (bit3). Needs the switch low after power-up (bit6). Auto-disarms after 10 s on the ground.
- [ ] **5. ANGLE sign check per axis** at ~30 % throttle. Roll right → 1 + 4, roll left → 2 + 3, nose down → 1 + 3, nose up → 2 + 4, clockwise → 3 + 4.
- [ ] **6. Stopping the motors.** Kill switch (immediate), radio off (≤ 100 ms, then core failsafe and disarm), debugger halt (watchdog ≤ 20 ms), killing `fc-link` mid motor test (≤ 500 ms).
