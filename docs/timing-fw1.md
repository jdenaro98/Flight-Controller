# FW-1 timing results (WP8)

Measured 2026-11-03 on the NUCLEO-H723ZG (520 MHz, D-cache on), firmware on `fsw-wp8`: ICM-42688-P at 1 kHz on the IMU executor, plus GPS (10 Hz), QMC5883L (100 Hz), BMP388 (50 Hz) and the engineering link streaming everything to `fc-link` at 921600 baud. The board sat still on the desk for 628 s; `fc-link` recorded 540 s of it.

How it is measured (`boards/nucleo-h723zg/src/timing.rs`, `imu.rs`):
- The DWT cycle counter (`CYCCNT`, 1.92 ns per count) is read in the EXTI15_10 interrupt, ahead of embassy's handler, when the IMU's INT1 line fired. That is the sample time; `ImuSample.t_us` is now dated to it.
- The IMU task reads `CYCCNT` again when it wakes and right after `BUS.imu.publish`.
- CPU load comes from the `embassy-executor` `trace` hooks: cycles between "poll start" and "idle" for either executor, nested polls counted once.

## Results against ICD-001 and the FW-1 "Done when" list

| Quantity | Requirement | Measured (10 min) | |
|---|---|---|---|
| Dropped IMU samples | 0 over 10 min (Done when 1) | 0 gaps between INT1 edges, 0 INT timeouts, 0 unstamped wakes, 0 topic misses; `fc-link`: 0 `t_us` gaps, 0 board-missed, 0 wire errors in 533,482 samples | ✓ |
| Sample-to-publish (INT1 edge → `ImuSample` on the bus) | ≤ 250 µs | mean ~14 µs, worst 22.8 µs | ✓ |
| INT1 edge → IMU task running | | mean 1.25 µs, worst 2.36 µs | |
| Period jitter (largest change between consecutive periods) | ≤ 50 µs | typically 0.7-1.3 µs per second, worst 16.2 µs | ✓ |
| IMU period | | 1022.2 µs mean (1013.8-1030.0 µs extremes): the ICM-42688's clock runs ~2.2 % slow against the MCU | |
| CPU load, everything | | 2.14 % (worst second 2.16 %) | |
| CPU load, IMU executor | | 0.82 % (worst second 0.85 %) | |

Other sensors over the same run: compass and baro 0 I2C errors, 0 invalid; GPS 0 receive or checksum errors (no fix indoors). One `mag: no data ... configuring again` warning at 0.28 s right after boot; it recovered at 0.29 s.

## Notes

- **Where the 16 µs jitter comes from.** Edge → wake never exceeded 2.4 µs, so the scheduler isn't the cause. The edge stamp itself was late: the EXTI interrupt (priority 1) can only be held off by code that masks all interrupts. The likely source is a critical section in thread mode, most probably `defmt-rtt`, which holds one while it encodes a log line (the 1 Hz stats lines are long and full of floats). Only 19 of ~620 one-second windows showed more than 3 µs. Well inside the budget; if it matters for FW-2, shorten the log lines or move to a defmt transport that doesn't mask interrupts.
- **The ICM clock.** 1022 µs instead of 1000 µs is the chip's own oscillator (the MCU clock is itself ~1 % fast against GPS, see the WP5 notes). It is a steady offset, not jitter, and the 1 kHz loop in FW-2 is driven by INT1, so it simply runs at ~978 Hz. If an exact rate matters, the ICM-42688 can be clocked from an external 32 kHz CLKIN.
- **`t_us` now means sample time.** Before WP8 it was the task's wake time; the difference is the 1-2 µs edge → wake delay, so logs from before and after are comparable.
- **Load is a lower bound.** Interrupt handlers that run while both executors are idle (EXTI, DMA, time driver) aren't counted. They are tens of cycles each.
