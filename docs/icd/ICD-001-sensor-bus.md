# ICD-001 Sensor Bus

Status: draft v0.1
Producer: `sensor_models` (sim) / drivers (target) / HIL link (PC -> board)
Consumer: `fsw_estimator`, `fsw_mode_logic` (health only), logger

This is the hardware-abstraction boundary. Every IMU, mag, GPS or baro driver must output exactly these messages, already rotated into body frame `B`, calibrated, and in SI units. The estimator never knows which part number produced them.

## ImuSample (1 kHz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | Sample time (mid-point of decimation window) |
| `gyro_b` | [f32;3] | rad/s | B | Filtered/decimated, bias-calibrated (static bias only; estimator owns dynamic bias) |
| `accel_b` | [f32;3] | m/s² | B | Specific force (reads −g on z at rest level: `[0,0,-9.81]`) |
| `gyro_raw_b` | [f32;3] | rad/s | B | Highest-rate unfiltered sample, for notch/FFT and autotune logging |
| `temp_c` | f32 | °C | | Diagnostics, temperature compensation later |
| `clip_count` | u16 | count | | Samples saturated since last message |
| `valid` | bool | | | False if driver detected a fault this period |
| `instance` | u8 | | | 0..N-1, for redundant IMUs later |

## MagSample (50-100 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `field_b` | [f32;3] | G | B | Hard- and soft-iron calibrated |
| `valid` | bool | | | |
| `instance` | u8 | | | External GPS-mast compass is typically instance 0 |

## BaroSample (25-50 Hz)
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `pressure_pa` | f32 | Pa | |
| `temp_c` | f32 | °C | |
| `valid` | bool | | |

## GpsFix (5-10 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | Time of fix (use receiver time pulse/PPS alignment if available) |
| `lat_rad` | f64 | rad | LLA | f64: f32 gives ~1 m resolution at Earth scale, not enough |
| `lon_rad` | f64 | rad | LLA | |
| `alt_m` | f32 | m | LLA | Above ellipsoid |
| `vel_n` | [f32;3] | m/s | N | |
| `h_acc_m` | f32 | m | | Receiver horizontal accuracy estimate |
| `v_acc_m` | f32 | m | | |
| `s_acc_mps` | f32 | m/s | | Speed accuracy |
| `num_sats` | u8 | | | |
| `fix_type` | u8 | enum | | 0 none, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed |
| `valid` | bool | | | |

## RcInput (50-500 Hz, protocol dependent)
Kept here because it's a hardware input with the same abstraction rule (protocol-specific driver, normalized output).
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `channels` | [f32;16] | normalized | −1..+1 (throttle 0..1 after mapping in ICD-005 `rc_map`) |
| `rssi` | u8 | % | |
| `failsafe` | bool | | Receiver-reported failsafe |
| `valid` | bool | | False on timeout |

## Timing budget
| Message | Max delay sample -> core | Max jitter |
|---------|--------------------------|-----------|
| ImuSample | 250 µs | 50 µs |
| MagSample | 5 ms | |
| BaroSample | 10 ms | |
| GpsFix | 200 ms (receiver dependent, estimator must compensate) | |

## Open items
- [ ] Confirm IMU ODR / anti-alias filter settings for ICM-42688-P (datasheet AAF + UI filter) and whether decimation happens in the IMU FIFO or in the driver.
- [ ] Choose baro part (affects nothing here, only the driver).
- [ ] GPS receiver model and whether it provides PPS for time alignment.
