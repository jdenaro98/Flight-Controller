# FW-2 timing results (WP6)

Measured 2026-11-16 on the NUCLEO-H723ZG (520 MHz, D-cache on), firmware from `fw2-wp6`: the 1 kHz control loop and the bench arming gate on the IMU executor, DShot600 on TIM1 CH1-4 after every step, the ELRS receiver on CRSF (USART1, 244 channel frames/s, LQ 100 %), GPS (10 Hz, no fix indoors), QMC5883L (100 Hz), BMP388 (50 Hz) and the engineering link at 2 Mbaud streaming every `ImuSample` and `ActuatorCommand` plus everything else. Bench gate disarmed (no props-off ack), so every frame was DShot 0; the ESC wasn't powered. `fc-link` recorded 609.6 s (`tools/fc-link/logs/wp6-10min`), the defmt log covered 654 s (`logs/wp6-defmt.log`).

The measurement points are the ones from FW-1 WP8 (`timing.rs`, see `timing-fw1.md`) plus the control loop's `LoopStatus` (`control.rs`) and the motor task's 1 Hz summary (`motors.rs`).

## Results against the FW-2 "Done when" list

| Quantity | Requirement | Measured (10 min) | |
|---|---|---|---|
| Control steps missed (an `ImuSample` the loop never stepped on) | 0 (Done when 1) | 0 in 616,385 steps | ✓ |
| Overruns (step > 200 µs budget) | 0 (Done when 1) | 0 | ✓ |
| IMU samples lost | 0 (Done when 1) | 0 gaps, 0 INT timeouts, 0 FIFO overruns on the board; `fc-link`: 0 `t_us` gaps, 0 board-missed in 602,265 samples | ✓ |
| IMU INT1 edge → DShot DMA started | ≤ 250 µs (Done when 2) | mean ~87 µs, worst 100.0 µs | ✓ |
| IMU INT1 edge → last DShot bit leaves | ≤ 250 µs (plan, WP6) | ≤ 150 µs: worst edge → DMA start 100.0 µs + worst frame 47.2 µs + at most 2 bit periods (3.3 µs)[^dshot19]. Sum of worst cases, so an upper bound | ✓ |
| Command published → DShot DMA started (allocation → ESC) | < 100 µs (ICD-004, Done when 2) | mean ~2.4 µs, worst 4.8 µs | ✓ |
| Control step (loop wake → command published) | | mean 1.9 µs, worst 3.3 µs | |
| Worst time per stage (all stubs) | | est 1.49, mode 1.07, pos 1.10, att 1.10, rate 1.11, alloc 1.11 µs (worst of any second) | |
| Loop rate | | 978.5 Hz mean (977.6 Hz slowest second): the ICM clock, see `timing-fw1.md` | |
| DShot frame (DMA start → last burst written) | ~30 µs[^dshot19] | 32-47 µs | |
| CPU load, everything | | 5.47 % (worst second 5.49 %) | |
| CPU load, IMU executor | | 2.87 % (worst second 2.88 %) | |
| `ActuatorCommand` on the link | | 602,265 sent, 0 `actuator_missed`, 0 gaps in `t_us` | ✓ |
| Link load at 2 Mbaud | ≤ 65 % (ICD-007) | mean 52.5 %, worst second 53.2 %; 0 lost bytes, 0 bad frames | ✓ |

Other numbers from the same run:
- IMU period 1008.5-1037.9 µs, jitter (largest change between consecutive periods) worst 29.1 µs, ≤ 3 µs in 628 of 652 one-second windows (ICD-001 ≤ 50 µs). FW-1 saw 16.2 µs worst; the extra thread-mode logging (rc, motors, loop, bench) makes more of the defmt critical sections that delay the edge stamp, see the FW-1 note.
- IMU INT1 edge → `ImuSample` published: mean 80.6 µs, worst 93.5 µs. The driver now reads 8 FIFO packets (8 kHz averaged to 1 kHz) per INT1 at 16.25 MHz SPI, so this is longer than FW-1's 14 µs; it's most of the edge → DShot time.
- Motor driver: 616,424 frames, 0 missed commands, 0 DMA timeouts, 29 stale (all in the first second, before the IMU's ~47 ms init: the driver sends motor stop until the first command).
- RC: 244 channel frames/s, LQ 100 %, 0 rx errors, 13 frames dropped for a bad CRC in 10 min (~150,000 frames; spread out, not bursts; the parser resyncs). `RcInput` on the link 28,840 (47/s, the 50 Hz decimation).
- Mag: one `no data from the QMC5883L, configuring again` at 412.9 s, back 10 ms later (4 stale samples). Its readings are suspect, see below.
- Reset cause at boot: software (the probe). No watchdog reset.

## Link priority fix (the WP5 actuator misses)

The WP5 run lost 2 of 296,390 `ActuatorCommand`s on the link. Both were at exactly 258.000 s and 259.000 s board time: the 1 Hz `LinkStatus` and `LoopStatus` go out within ~1 ms of every whole second, and in those two seconds a `MagSample` and an 83-byte `RcInput` landed in the same millisecond. About 240 B on top of the IMU and actuator frames kept the UART busy for more than one control period, and the link task served the actuator stream last (after IMU and every other topic), so one command was overwritten on the bus. It only happens when the 50 Hz RC send drifts into the 1 Hz burst, which is why it was rare.

WP6 changes the link task (`main.rs`) to serve `ImuSample` first, then `ActuatorCommand`, then everything else. A per-step stream can now only be held up by one other frame (≤ 83 B, ~0.4 ms), never a whole burst. This run, with RC live for all 610 s: 0 actuator misses, 0 IMU misses. ICD-007 "Send priority" documents it.

## Notes

- **Done when 1 and 2 are met** with everything running. Done when 5's "halting the debugger stops all motors" is the IWDG path, already seen on the bench (`reset: the IWDG watchdog fired` after a halted probe, WP4).
- **The first try** (RC off) stopped at 110 s when the board dropped off USB; to that point it was also clean (108,061 commands, 0 missed). Logs in `logs/wp6-try1-110s`. After the replug, `probe-rs run` couldn't attach to the running core and needed `--connect-under-reset`.
- **Compass readings look wrong.** In this run and in the WP5 run the QMC5883L's y and z stay near 0 and x wanders between about 0 and -0.36 G, where the FW-1 WP6 bring-up on 2026-10-30 read |B| ≈ 0.465 G on three axes. Probably a wiring or mounting change on the bench, not timing; worth checking before the estimator work in M5.

[^dshot19]: As measured on the H723 in FW-2, kept as history. Since the 2026-12-05 DShot fix (a leading idle row in `fill_burst`, found with the F767 loopback; see `timing-fw3.md`) the burst is 19 bit periods: the frame is ~32 µs and the first bit leaves at most 3 bit periods (5 µs) after the DMA starts.
