# FW-3 timing and bench results (WP8, M5 closeout)

Results of `bench-flight-core.md` on both bench boards:

- **NUCLEO-F767ZI** (216 MHz, 2026-12-05): the M5 closeout board. Size, the disarmed 10-minute run, the armed repeat and bench checks 3-6. Two stop checks are still open (they need the ESC and the radio).
- **NUCLEO-H723ZG** (520 MHz, 2026-11-23): the disarmed runs and the first pass of checks 3-4. The board was damaged before the armed repeat.

Follow-ups found on the way are listed at the end.

## NUCLEO-F767ZI (2026-12-05)

Firmware from `m5-closeout` (the WP8 flight core, plus the DShot leading idle row and `MOTOR_MAP` below, committed in `6bb8fbd`), built with `cargo build --release` in `fsw/boards/nucleo-f767zi` (`target-cpu=cortex-m7`) and run with `probe-rs run --chip STM32F767ZITx`. Same tasks and link streams as the H723 run. Logs (gitignored) in `tools/fc-link/logs/f767-m5-*`.

### Size

Sections of `target/thumbv7em-none-eabihf/release/nucleo-f767zi` at `6bb8fbd`:

| Section | Bytes |
|---|---|
| `.vector_table` | 504 |
| `.text` | 217,012 |
| `.rodata` | 13,712 |
| `.data` | 2,056 |
| `.bss` | 16,744 |
| `.uninit` | 1,024 |
| **Flash** (vector + text + rodata + data) | **233,284 (11.1 % of 2 MiB; 12.7 % of the 1,792 KiB the linker may use)** |
| **SRAM1** (data + bss + uninit) | **19,824 (19.4 KiB of 368 KiB, 5.3 %)** |

The stack is in DTCM (128 KiB) and the DMA buffers in SRAM2 (16 KiB, non-cacheable).

### Disarmed, 10 minutes

Board still on the desk, radio on (`RcInput` 27,592 frames), gate disarmed. `fc-link --duration 600` (`f767-m5-timing`), defmt in `f767-m5-defmt.log`.

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Missed / overruns / IMU timeouts | 0 | 0 / 0 / 0 in 591,777 steps over the 600 s recording (defmt `loop run:` 622,357 steps at 630 s, same counts). 1 dt reject at start, as on the H723 | ✓ |
| Worst control step | ≤ 100 µs | 57.1 µs | ✓ |
| IMU edge → command (`edge->cmd max`) | | 199.7 µs | |
| IMU INT1 → DShot (`edge->dshot` max) | ≤ 250 µs | 210.1 µs | ✓ |
| Worst time per stage | record | est 29.4, ml 20.6, pos 9.2, att 4.1, rate 6.0, alloc 5.0 µs | |
| Loop rate | | 987.94 Hz mean, 987.87 Hz slowest second | |
| CPU load | record | 19.0 % (worst second 19.1 %), IMU executor 10.5 % (worst 10.5 %) | |
| Link at 2 Mbaud | ≤ 65 %, 0 lost / bad | mean 52.0 %, worst second 52.6 %. 0 lost bytes, 0 bad frames, 0 overflows, 0 bad payloads, 0 ICD mismatches, 0 IMU or actuator missed | ✓ |

Against the H723, the step and CPU roughly double (216 vs 520 MHz). `target-cpu=cortex-m7` matters here: without it LLVM does the f64 maths in software and the worst step was 117 µs.

### Armed repeat

Gate and mode logic armed in ANGLE, props off, ESC on. The run held the throttle channel at 0.23 for 43 s (`f767-m5-arming-d`, board time 715.7-758.7 s), so mode logic stayed landed (see bench check 5 below).

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Missed / overruns / IMU timeouts / dt rejects | 0 | 0 / 0 / 0 / 0 in 41,487 steps | ✓ |
| Worst step | ≤ 100 µs | 94.2 µs (`run_step_max_us` 98.8 µs) | ✓ |
| Worst time per stage | record | est 29.2, ml 25.2, pos 9.2, att 11.4, rate 9.6, alloc 28.9 µs | |
| IMU INT1 → DShot | ≤ 250 µs | 228 µs (edge → command 236 µs, command → DShot ≤ 21 µs) | ✓ |
| CPU load | record | 22.4 % (worst 22.8 %), IMU executor 13.8 % (worst 14.3 %) | |
| Link | ≤ 65 %, 0 lost / bad / missed | worst second 52.6 %, 0 tx errors, 0 IMU or actuator missed. DShot 0 stale, 0 missed | ✓ |
| RC | | LQ 99-100 %, no new CRC errors | |

**The margins are thin.** Armed, the worst step is 99 µs against the 100 µs line, and INT1 → DShot is 228 µs against 250 µs. Both pass, but there's little headroom for M6 work on this board. Options, cheapest first:

- Raise the IMU SPI clock from 13.5 MHz toward the ICM-42688-P's 24 MHz limit. The FIFO read is most of the ~115 µs edge → publish.
- The I- and D-caches are already on (`memory.rs`). Next would be the hot flight-core state in DTCM and the step code in ITCM (16 KiB).
- Trim the allocator's saturated-case iterations. Alloc goes from ~5 µs disarmed to ~29 µs when saturated.

### Bench checks 3-6

- **DShot output bug, found and fixed first.** The `dshot_loopback` example (a motor pin jumpered to PA0/D32, captured by TIM2 CH1) showed some frames one bit longer, shifted right, often with a valid CRC. Embassy turns on the timer's update DMA request before the DMA stream, so the first burst row could go out twice. Fix: a leading idle row in `fill_burst` (`LEAD_BITS` 1, `BURST_LEN` 19). The frame is now 19 bit periods (~32 µs), and the first bit leaves at most 3 bit periods after the DMA starts. The loopback harness also needed CC1DE dropped before each re-arm (a latched capture request). After both, all four pins pass the loopback.
- **3. Attitude: pass**, with the IMU breakout chip face up and the X arrow forward (`IMU_ROT = Roll180`). Roll right gave +roll, nose down gave −pitch, clockwise gave +yaw, and flat returned to ~0. The compass direction check (all three axes change, heading moves with yaw) is still to do; |B| will vary with heading until the hard-iron calibration (M7).
- **Motor order: `MOTOR_MAP = [2, 3, 0, 1]`** for this wiring: out0 PE9/D6 front left, out1 PE11/D5 rear right, out2 PE13/D3 front right, out3 PE14/D38 rear left. All four directions were right, so no reversals.
- **4. Arming: pass, rows a-d.** Arm flat; refuse with throttle up (bit1); refuse when tilted (bit3, gate armed with motors off); auto-disarm after 10 s on the ground (`disarm_preflight_s`), with the gate staying armed.
- **5. ANGLE signs: pass, all five cases, in two runs.** Motor deltas against the flat baseline for roll right (1 + 4), roll left (2 + 3), nose down (1 + 3), nose up (2 + 4) and clockwise (3 + 4), plus counter-clockwise (1 + 2). The sign chain (attitude error → rate demand → torque → allocation → `MOTOR_MAP`) matches `fc-core/tests/bench_signs.rs`. The response looks messy on the bench: below a throttle channel of ~0.40 mode logic stays landed (takeoff needs collective ≥ `takeoff_thr_frac` × hover = 0.123), so the integrators are frozen, airmode is off and the allocation saturates almost all the time.
- **6. Stopping the motors:**
  - **Kill switch: pass.** Command 0 within 1.3 ms of the first switch-off RC frame (`DisarmedSwitch` 0.94 ms).
  - **Radio off: pass.** Gate `DisarmedRcLost` and command 0 at 101 ms after the last RC frame (the 100 ms RC timeout + ~1 ms). Landed at idle, so the core disarmed 0.6 s later (`checks 0x0001`) instead of going to mode 7; that's the ICD-003 rule for an RC loss on the ground. With the radio back on and the arm switch still on, nothing re-armed (gate edge, core bit6).
  - **Link loss during a motor test: PENDING.** Needs the ESC and the radio.
  - **Debugger halt: PENDING.** Needs the ESC and the radio.
- **Props-off motor heating.** Armed at a throttle of 0.23, motors 1 and 2 got warm within ~45 s and sounded rough. The commands oscillated at ~130 Hz, 10-17 % of full scale. Desk-coupled motor vibration raises gyro noise from ~0.01 to ~0.1 rad/s, and the D term (±0.36, `dterm_lpf_hz` 100) passes it on. DShot had 0 stale or missed frames, so this is the loop, not the ESC.

## NUCLEO-H723ZG (2026-11-23)

Measured 2026-11-23 on the NUCLEO-H723ZG (520 MHz, D-cache on), firmware from `fw2-wp8` with the FW-3 WP8 patch staged (base `b5b8088`), built with `cargo build --release` and flashed with `probe-rs` 0.32.0. Running: the 1 kHz control loop with the whole Rust flight core (estimator → mode logic → position → attitude → rate → allocation) and the bench gate on the IMU executor, DShot600 on TIM1 CH1-4 after every step, GPS (10 Hz), QMC5883L (100 Hz), BMP388 (50 Hz), and the engineering link at 2 Mbaud carrying every `ImuSample`, every 2nd `ActuatorCommand` and the new flight-core telemetry.

Conditions, which differ from the procedure:
- **Radio off.** `RC lost` the whole run, so the CRSF parser was idle, and `RcInput` on the link carries the lost state only.
- **No GPS fix** (indoors, 0 satellites), so `pos_valid` stayed false.
- **Board not flat.** It sat at about 27° roll, 21° pitch (accel ≈ [3.4, -4.1, -8.2] m/s²). Mode logic reported `checks 0x0009` (bit0 RC, bit3 tilt) all run. That's expected and doesn't change the loop's work.
- **No ESC connected.** The gate was disarmed (no props-off ack), so every frame was DShot 0 into open pins. Every stage runs every step armed or not, so the timing holds.

`fc-link --duration 600` recorded 600.0 s (`tools/fc-link/logs/wp8-timing`). The defmt log covered 621 s (`tools/fc-link/logs/wp8-defmt.log`). Both are gitignored.

### Size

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

### Results against the FW-3 "Done when" list (disarmed, 10 min)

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

#### Frames per message type (600 s)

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

### Notes

- **The worst step, worst estimator stage and worst latency are all in the second ending at 7.0 s**, when the estimator came up after the IMU bias period (`att_valid` went true at 7.1 s). From 8 s on, the worst step was 47.7 µs and the estimator's worst was 21.3 µs. Before that the step was ~3 µs (the core waits on `att_valid`), and edge → DShot ~88 µs, as in FW-2.
- **1 dt reject**, already counted in the first `LoopStatus` (board time 6.0 s) and none after. Most likely the very first step, which has no previous sample to measure dt from. Not checked further.
- **Mag: two `no data from the QMC5883L, configuring again`**, at 254.05 s and 495.12 s. Each was back 10 ms later, with 4 stale samples, 0 I2C errors and no effect on the loop. FW-2 saw one in 10 min. Worth watching.
- **Compass reads on three axes again**: field ≈ [0.31, 0.18-0.22, -0.37-0.39] G, |B| 0.51-0.54 G (bring-up read ≈ 0.465 G). The FW-2 "y, z near 0" problem looks fixed, but the bench check in section 3 (all three axes change as the board turns) hasn't been done yet.
- Reset cause at boot: software (the probe). No watchdog reset.

### Radio-on repeat (disarmed, 5 min)

Same firmware, reflashed. ELRS receiver paired and live, ESC unpowered, gate disarmed. The board sat tilted at about 32° roll, 19° pitch until ~150 s, then was moved and sat at about 6° roll, 18° pitch, so `checks` went from 0x0008 to 0x0000. `fc-link --duration 300` recorded 300.0 s (`tools/fc-link/logs/wp8-rc-timing`), defmt in `wp8-rc-defmt.log`.

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Missed / overruns / IMU timeouts | 0 | 0 / 0 / 0 in 303,538 steps (1 dt reject, again in the first seconds) | ✓ |
| Worst step | ≤ 100 µs | 48.7 µs, mean 27.0 µs | ✓ |
| Worst stage | record | est 33.8 (at 2.0 s, estimator start. 20.5 after 8 s), ml 21.0, pos 9.1, att 1.6, rate 2.1, alloc 1.8 µs | |
| Edge → DShot | ≤ 250 µs | 132.9 µs worst | ✓ |
| CPU load | record | 8.92 % (worst second 9.26 %), IMU executor 5.49 % (worst 5.82 %) | |
| Link | ≤ 65 %, 0 lost / bad / missed | mean 51.7 %, worst second 52.6 %. 0 lost bytes, 0 bad frames, 0 IMU or actuator missed | ✓ |
| RC | | 230-244 channel frames/s, LQ 100 % (worst second 87 %), RSSI -44 to -56 dBm, 0 rx errors, 6 bad CRC in 5 min. `RcInput` on the link 14,357 (~48/s) | |

With the radio live, CPU goes up ~0.2 % and the link ~1 %. Everything else is the same as the radio-off run.

Also in this run:
- **Baro init NACK at boot**: `baro: init failed: I2c(I2c(Nack))` at 0.0003 s, up 0.5 s later on the retry, then 50 samples/s with 0 I2C errors. It wasn't seen in the first run, and the BMP388 may need a few ms more after power-up/reset.
- One more `mag: no data from the QMC5883L, configuring again` at 14.5 s.

### Armed repeat (radio on, ESC on, props off)

Not done on the H723: the board was damaged in 2026-11 (reversed ESC harness) before this run. Done on the F767 instead, see "NUCLEO-F767ZI" above. The original plan, per `bench-flight-core.md` section 2: gate and mode logic armed in ANGLE, throttle ~30 %, 1 minute, `fc-link` recording.

| Quantity | Requirement | Measured | |
|---|---|---|---|
| Missed / overruns / IMU timeouts | 0 | not run | |
| Worst step | ≤ 100 µs | not run | |
| Per-stage worst | record | not run | |
| Edge → DShot | ≤ 250 µs | not run | |
| CPU load | record | not run | |
| Link worst second, lost bytes, bad frames, IMU / actuator missed | ≤ 65 %, 0, 0, 0 | not run | |
| RC (frames/s, LQ, CRC drops) | | not run | |

### Bench checks 3-4, first pass (radio on, ESC unpowered)

`fc-link --props-off` recording (`tools/fc-link/logs/wp8-checks34`), defmt in `wp8-rc-defmt.log` (board time 370-515 s).

**Orientation convention.** The firmware takes the IMU breakout as **chip face up, X arrow forward** (`board.rs` `IMU_ROT = Roll180`). So body forward = chip +x, right = chip −y, down = chip −z, and the chip's +Z marking (out of the top of the package) points **up** when level. The first pass held the board with the chip's +z marking down (chip face down), so "flat" read roll ≈ 175°. That is the convention we're keeping (no code change). Hold the board chip face up for every bench check.

- **3. Signs: pass** (relative to the inverted hold). Roll right raised roll by about 65° (through ±180°), nose down took pitch to −49°, clockwise raised yaw by about 100°, and each came back. Euler pitch and yaw are the nose's elevation and heading whatever the roll, and roll follows the rotation about body x, so these are the right signs. "Back flat → ~0" still has to be seen chip face up.
- **3. Compass: not done.** The QMC5883L is on the GPS module, which didn't move with the IMU board (field constant at [0.38, 0.55, −0.29] G). |B| read 0.72-0.74 G against 0.51-0.54 G earlier, so something magnetic was nearer the module.
- **4. Arm flat: redo.** The gate armed (`bench: Armed (now FlightCore)`), but the core refused with `checks 0x0008` (tilt) because the board read inverted. Auto-disarm was not reached.
- **4. Throttle > 5 %: pass.** `bench: ArmRefusedThrottle`, core `checks 0x000a` (bit1 throttle + bit3 tilt).
- **4. Tilt > 30°: pass.** The gate armed, the core refused (`armed false`, bit3), and motors stayed at DShot 0.
- Arm switch on AUX1 (ch5) and mode switch on ANGLE, as `radio.toml`. Bit5 (requested mode unavailable) was never set.

#### Redo, chip face up (board time 634-700 s)

- **3. Back flat: pass.** Chip face up, roll and pitch settled to within ±3° in a few seconds (e.g. −1.6 / −0.3° at 644 s).
- **4. Arm flat: pass.** At 649.56 s `bench: Armed (now FlightCore)` and `core: mode 2 armed true` in the same millisecond. At 659.56 s, **10.0 s later**, the core auto-disarmed itself (`mode 0`, `disarm_preflight_s`) and the gate stayed armed. The core then held `checks 0x0040` (bit6, arm switch not seen low) until the switch went off at 671.8 s, then 0x0000. That's the bit6 re-arm guard working, without the power-cycle case.
- **3. Compass: axes change, magnitude off.** Turning the GPS module with the board, all three axes changed (e.g. [0.37, 0.55, −0.29] → [−0.36, 0.30, 0.37] G). |B| moved between 0.59 and 0.77 G with orientation instead of staying ≈ 0.46 G. That's the uncalibrated hard-iron offset (~0.36 G in the chip's x-y plane, `board.rs` `MAG_ROT` note) plus whatever raised it from 0.51 to 0.72 G at rest today. Calibration is M7, so a direction check is all this can give.
- Still open in check 4: power-cycle with the arm switch on.

### Bench checks 3-6 (`bench-flight-core.md`)

Not finished on the H723 (board damaged). Done on the F767, see "NUCLEO-F767ZI" above. The original list:

- [ ] **3. Attitude follows the board.** Roll right gives +roll, nose down gives −pitch, clockwise gives +yaw, and roll and pitch return to ~0 when flat. Compass |B| ≈ 0.46 G, all three axes change.
- [ ] **4. Arming through mode logic.** Arms flat with low throttle. Refuses throttle > 5 % (bit1) and tilt > 30° (bit3). Needs the switch low after power-up (bit6). Auto-disarms after 10 s on the ground.
- [ ] **5. ANGLE sign check per axis** at ~30 % throttle. Roll right → 1 + 4, roll left → 2 + 3, nose down → 1 + 3, nose up → 2 + 4, clockwise → 3 + 4.
- [ ] **6. Stopping the motors.** Kill switch (immediate), radio off (≤ 100 ms, then core failsafe and disarm), debugger halt (watchdog ≤ 20 ms), killing `fc-link` mid motor test (≤ 500 ms).

## Follow-ups

- **Gyro and D-term filtering before M8**: lower `dterm_lpf_hz` (~50-70 Hz) or go second-order, add a gyro LPF / notch, soft-mount the FC, and RPM filtering with bidirectional DShot. Until then keep armed props-off runs to 10-15 s.
- **AM32 ignores DShot after a board reset, reflash or halt** until the ESC is power-cycled. Check the AM32 settings (signal timeout, arming) and consider holding the motor pins low from reset until the first frame. Fix before M8.
- **Baro / mag I2C init at boot**: `baro: init failed: I2c(Nack)` on the first try (H723 radio-on run) and the occasional `mag: no data ... configuring again`. Look at the init ordering and arbitration on the shared I2C1.
- **DShot frame-done outlier**: one 82 µs frame (worst; usually ~58 µs) in the F767 10-minute run. Find what delays the DMA-complete wake.
- **F767 timing headroom** (see "The margins are thin" above). In flight the worst step was 143 µs in HIL; it is 95 µs since M6 (`bench-hil.md`, Results). The IMU SPI clock is still 13.5 MHz.
- **Compass hard-iron calibration** (M7).
- **H723 examples don't link** (`gps_raw`, `i2c_scan`, `imu_slew`, `imu_whoami`, `qmc_raw`: missing `_embassy_trace_*` stubs; fails on HEAD too).
- **Stop checks still open on the F767**: link loss during a motor test and the debugger halt.
