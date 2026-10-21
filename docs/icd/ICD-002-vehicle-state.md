# ICD-002 Vehicle State

Status: draft v0.1
Producer: `fsw_estimator` (estimated) / `plant_6dof` (truth, sim only)
Consumer: all controllers, `fsw_mode_logic`, telemetry, logger

The same `VehicleState` bus is produced by the plant (truth) and the estimator. A variant switch in `harness_closed_loop` picks which one feeds the controllers, so M2 (truth) and M3 (estimated) differ by one switch.

## VehicleState
| Field | Type | Unit | Frame | Rate | Notes |
|-------|------|------|-------|------|-------|
| `t_us` | u64 | µs | | 1 kHz | Time of validity |
| `q_nb` | [f32;4] | | N<-B | 1 kHz | Unit quaternion, scalar first |
| `rate_b` | [f32;3] | rad/s | B | 1 kHz | Bias-corrected, filtered body rates |
| `ang_accel_b` | [f32;3] | rad/s² | B | 1 kHz | Optional; filtered derivative, used for D-term/feed-forward and autotune |
| `accel_n` | [f32;3] | m/s² | N | 1 kHz | Kinematic acceleration (gravity removed) |
| `vel_n` | [f32;3] | m/s | N | 1 kHz | |
| `pos_n` | [f32;3] | m | N | 1 kHz | Relative to `home` |
| `gyro_bias_b` | [f32;3] | rad/s | B | 1 kHz | Estimator's current bias estimate (diagnostics) |
| `att_valid` | bool | | | | Attitude usable for angle mode |
| `vel_valid` | bool | | | | Horizontal velocity usable |
| `pos_valid` | bool | | | | Horizontal position usable |
| `alt_valid` | bool | | | | Vertical position usable |
| `att_std_rad` | f32 | rad | | | 1-sigma tilt uncertainty |
| `pos_std_m` | [f32;3] | m | N | | 1-sigma position uncertainty |
| `on_ground` | bool | | | | Landed detector output |

## HomePosition (on arming / on demand)
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `lat_rad`, `lon_rad` | f64 | rad | Origin of `N` |
| `alt_m` | f32 | m | |
| `valid` | bool | | |

## Requirements (to verify in M3)
- Tilt error < 2° (1σ) in hover with sensor noise and default biases; < 5° during aggressive maneuvers.
- Heading error < 5° with mag; drifts gracefully (and `att_std_rad` grows) without it.
- Estimator output latency relative to `ImuSample.t_us` < 1 control period.
- Validity flags must drop *before* the estimate is unusable (test with GPS dropout, mag disturbance, IMU clip).

## Open items
- [ ] Decide whether wind estimate lives here or in a separate message.
- [ ] Decide whether to publish separate "fast attitude" (1 kHz) and "nav" (50-100 Hz) messages if the EKF can't run at 1 kHz on target.
