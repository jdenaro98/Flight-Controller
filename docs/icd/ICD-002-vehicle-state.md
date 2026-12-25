# ICD-002 Vehicle State

Status: draft v0.1
Producer: `fsw_estimator` (estimated; Rust `fc_core::estimator` on the target and in SIL) / `plant_6dof` (truth, sim only)
Consumer: all controllers, `fsw_mode_logic`, telemetry, logger

The same `VehicleState` bus is produced by the plant (truth) and the estimator. A variant in `harness_closed_loop` (`use_truth`, block `fsw_mil/state_source`) picks which one feeds mode logic and the controllers, so M2 (truth) and M3 (estimated) differ by one switch.

## VehicleState
| Field | Type | Unit | Frame | Rate | Notes |
|-------|------|------|-------|------|-------|
| `t_us` | u64 | µs | | 1 kHz | Time of validity |
| `q_nb` | [f32;4] | | N<-B | 1 kHz | Unit quaternion, scalar first |
| `rate_b` | [f32;3] | rad/s | B | 1 kHz | Bias-corrected, filtered body rates |
| `ang_accel_b` | [f32;3] | rad/s² | B | 1 kHz | Optional; filtered derivative, used for D-term/feed-forward and autotune. Stage-1 estimator outputs zeros (controllers differentiate `rate_b`) |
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

Stage-1 estimator (`models/fsw/fsw_estimator.slx`, `estimator_step.m`): `rate_b` = `gyro_b` − bias with no extra filtering (the IMU's AAF already filters it). `pos_n(3)` and `vel_n(3)` come from baro + accel and are relative to where the estimator started, assumed to be on the ground at home; the Rust makes the height relative to the arming point ("HomePosition"). GPS altitude is not used yet.

Uncertainty and validity (stage-1 heuristics, no covariance; see `est_status_update.m`):
- `att_std_rad` shrinks toward `est.att_std_min` (0.5°) while accel aiding is on, grows at 0.3°/s while it is gated off, and steps up 5° on an IMU clip. `att_valid` = initialized and `att_std_rad` < 10° and no clip in the last 1 s.
- `pos_std_m` N/E: h_acc/√2 on each fix, then grows like dead reckoning with a 0.3 m/s² acceleration error. D: 0.3 m with baro, growing 0.5 m/s without.
- `vel_valid` drops 1 s and `pos_valid` 2 s after the last fix (or when `pos_std_m` N/E exceeds 10 m); `alt_valid` 0.5 s after the last baro sample. These are set so the flags drop before the estimate is unusable.
- `on_ground` is a placeholder: |f| within 0.5 m/s² of g, rates < 0.1 rad/s, climb rate < 0.3 m/s and within 2 m of the start altitude (baro drift), all for 1 s. Since 2026-10-30 `fsw_mode_logic` has its own land detector that knows the throttle and the commanded descent (ICD-003), and nothing reads `on_ground` any more.
- Tilt reference: while GPS is fresh and shows a horizontal acceleration above 0.5 m/s², the attitude filter compares the velocity change over the last 1 s of fixes from GPS with the one from the IMU (rotated with the estimate), which stays right under sustained accelerations. Otherwise (not accelerating, no GPS, or just after an IMU clip) it uses gravity, down-weighting the accelerometer when |f| is away from g, and when the tilt error the gravity reference implies is over 2° (zero weight at 5°). A multirotor's accelerometer measures thrust, not gravity, so a held bank while accelerating sideways looks like a tilt error of the bank angle; |f| barely changes, so the norm gate misses it. An error that stays large for 0.5 s is corrected anyway (no lockout without GPS), and the post-clip boost bypasses the gate (2026-10-28, found by `fsw_attitude_ctrl` test 13).

Rust: `fc_msgs::VehicleState`, link/log ID 0x20 (FW-3). Estimator port: `fc_core::estimator`.

Verified (FW-3, M5): the port reproduces the `fsw_estimator` vectors (`hover`, `aggressive`) to single precision, flags exact. The vertical channel is compared to 1e-3 because the baro altitude is hypersensitive to 1 ulp of `powf` (MATLAB single `^`, libm `powf` and f64 `pow` all differ). On the target it runs every IMU sample (~978 Hz) with the measured `dt` (ICD-003 "Rust scheduling") and goes out on the link at ~98 Hz (`fc-link` `state.csv`). Bench 2026-11-22 (`docs/timing-fw3.md`): roll, pitch and yaw follow the board with the right signs, and roll and pitch settle within ±3° when flat.

## HomePosition (on arming / on demand)
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `lat_rad`, `lon_rad` | f64 | rad | Origin of `N` |
| `alt_m` | f32 | m | |
| `valid` | bool | | |

Rust: `fc_msgs::HomePosition`, ID 0x21.

Source (`est.home_source`):
- **0, from GPS** (flight firmware; the only value it accepts). `est.home_every_arm` chooses when: true (default) = on every arming, false = only on the first one since the flight core started (power-up, a reboot, or applying parameters).
  - Home is the first fix after arming that gives `pos_valid`, so within 0.1 s at 10 Hz. `pos_n` is relative to it from that step on. Height is 0 where the vehicle was armed, which also takes out the baro drift since power-up.
  - Before the first arming, home is the first 3D fix after power-up. That is provisional: it only gives `pos_n` an origin.
  - Armed without a usable fix (ACRO, ANGLE or ALT_HOLD): home is taken when the first good fix arrives, even in flight, so RTL returns to that point, not to the takeoff point. Until then `pos_valid` is false and an RC loss gives FAILSAFE (descend), as before.
  - Disarmed in the air and armed again within 10 s: the same flight, home stays.
- **1, fixed** (`est.home_*`): the Simulink models, their vectors and HIL, so `N` matches the plant's home. Arming doesn't move it.

`alt_m` is above the WGS-84 ellipsoid (ICD-000).

Taking home on arming is in the Rust only (`Estimator::request_home`, called by `ControlLoop`): `fsw_estimator` has no arming input. Tests: `fsw/hil/tests/home.rs`.

## Requirements (to verify in M3)
- Tilt error < 2° (1σ) in hover with sensor noise and default biases; < 5° during aggressive maneuvers.
- Heading error < 5° with mag; drifts gracefully (and `att_std_rad` grows) without it.
- Estimator output latency relative to `ImuSample.t_us` < 1 control period.
- Validity flags must drop *before* the estimate is unusable (test with GPS dropout, mag disturbance, IMU clip).

## Open items
- [ ] Decide whether wind estimate lives here or in a separate message.
- [ ] Decide whether to publish separate "fast attitude" (1 kHz) and "nav" (50-100 Hz) messages if the EKF can't run at 1 kHz on target. The stage-1 complementary estimator runs entirely at 1 kHz, so one 1 kHz VehicleState is enough for now; revisit with the EKF (stage 2).
- [x] The target took home from `est.home_*` (the sim's Seattle). Since 2026-12-25 it comes from GPS on arming.
- [ ] `fsw_estimator` doesn't model home on arming. It would need an `armed` input.
- [x] VehicleState is single everywhere, including `plant_6dof`'s truth copy, so the truth/estimate switch is a plain switch.
