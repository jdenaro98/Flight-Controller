# ICD-005 Vehicle and Board Configuration

Status: draft v0.1
Producer: parameter storage (target) / data dictionary or init script (sim)
Consumer: allocation, controllers, estimator, drivers, plant and sensor models (sim)

This is where "swap the hardware" happens. Sim and target load the same parameter set; `fc-link param` (M7) reads and writes it on the board. Parameters are grouped and called `group.name` everywhere. The tables below say what each one means; the ones a board stores, with their limits, are listed in `fsw/crates/fc-params/src/table.rs` ("Storage" below).

## BOARD (which board, how sensors are mounted)
| Param | Type | Unit | Example | Notes |
|-------|------|------|---------|-------|
| `board.rot_b_brd` | enum or [f32;4] | | `ROT_NONE` | Board-to-body rotation (common 90° steps as enum, quaternion for custom) |
| `board.imu_rot` | enum | | | Sensor-to-board rotation per IMU instance, from the board definition |
| `board.mag_rot` | enum | | | Per mag instance (external mags often rotated). For a mag on the GPS mast this is relative to the body, not the board |
| `board.imu_pos_b` | [f32;3] | m | [0,0,0] | IMU position relative to the CG, body frame (lever arm) |
| `board.imu_bus` | struct | | SPI1, CS=PA4, INT=PC4 | Board definition data, not tuned by the user |

`ROT_*` values (`fc_hal::Rotation`, `u8` encoding; never renumber). Each names how the child frame is turned relative to its parent, as ZYX Euler angles in 90° steps; the matrix maps child to parent (`v_parent = R · v_child`), same as PX4's `ROTATION_*`. Drivers apply `R_B_S = R_B_Brd · R_Brd_S`.

| Value | Name | Value | Name |
|---|---|---|---|
| 0 | `ROT_NONE` | 6 | `ROT_ROLL_180_YAW_180` (= pitch 180) |
| 1 | `ROT_YAW_90` | 7 | `ROT_ROLL_180_YAW_270` |
| 2 | `ROT_YAW_180` | 8 | `ROT_ROLL_90` |
| 3 | `ROT_YAW_270` | 9 | `ROT_ROLL_270` |
| 4 | `ROT_ROLL_180` | 10 | `ROT_PITCH_90` |
| 5 | `ROT_ROLL_180_YAW_90` | 11 | `ROT_PITCH_270` |

NUCLEO-H723ZG bench setup (2026-11-03): `board.imu_rot = ROT_ROLL_180` (breakout flat, chip face up, X arrow forward), `board.rot_b_brd = ROT_NONE`; the defaults in `fsw/boards/nucleo-h723zg/src/board.rs`. Bench-checked 2026-11-22 (FW-3 WP8): with the chip face up, attitude signs are right and flat reads ±3°; held chip face down it reads inverted (roll ≈ 175°), as it should.

## FRAME (geometry and mass)
| Param | Type | Unit | Example (5" quad-X) | Notes |
|-------|------|------|---------------------|-------|
| `frame.mass` | f32 | kg | 0.65 | |
| `frame.inertia` | [f32;3] | kg·m² | [3e-3, 3e-3, 5e-3] | Diagonal to start; autotune identifies K = τ_max/J, which gives the effective value |
| `frame.num_motors` | u8 | | 4 | |
| `frame.motor_pos_b` | [[f32;3];8] | m | ±0.08, ±0.08, 0 | Motor positions relative to CG in body frame. Index order follows PX4: quad-X 1 FR CCW, 2 RL CCW, 3 FL CW, 4 RR CW |
| `frame.motor_dir` | [i8;8] | | [+1,+1,-1,-1] | ICD-000 spin convention. Index order follows PX4: quad-X 1 FR CCW, 2 RL CCW, 3 FL CW, 4 RR CW |
| `frame.motor_axis_b` | [[f32;3];8] | | [0,0,-1] | Thrust direction (supports tilted motors) |
| `frame.drag_coeff` | [f32;3] | N/(m/s)² | | Plant and optionally estimator. Sea-level value (ρ = 1.225); the plant scales it by ρ/1.225 |
| `frame.preset` | enum | | QUAD_X | Convenience: fills positions/dirs for standard layouts |

### Motor index order
Motor indices (ICD-004 `motor[i]`, `frame.*[i]`) follow PX4's mixer geometry so PX4 references and ESC wiring diagrams line up. Positions are angles from body +x towards +y.

| Preset | 1 | 2 | 3 | 4 | 5 | 6 |
|--------|---|---|---|---|---|---|
| `QUAD_X` | front-right CCW | rear-left CCW | front-left CW | rear-right CW | | |
| `HEX_X` | right (90°) CW | left (−90°) CCW | front-left (−30°) CW | rear-right (150°) CCW | front-right (30°) CCW | rear-left (−150°) CW |

The sim parameter sets live in `models/plant/propulsion_params.m` (`'quad_x'`, `'hex_x'`, `'quad_x_7in'`).

Allocation reads `frame.num_motors`, `motor_pos_b`, `motor_axis_b`, `motor_dir`, `prop.kq`/`prop.kt`, `prop.idle` and `prop.thrust_expo`, and builds its effectiveness matrix and mixer from them at boot and on a parameter change (`models/fsw/alloc_params.m` → `alloc_init.m`, ICD-003). Changing the frame means changing these parameters. No mixer table is entered by hand.

## PROPULSION (motor + prop + battery)
| Param | Type | Unit | Example | Notes |
|-------|------|------|---------|-------|
| `prop.kt` | f32 | N/(rad/s)² | | Thrust coefficient at sea-level density (ρ = 1.225); the plant scales thrust by ρ/1.225 |
| `prop.kq` | f32 | N·m/(rad/s)² | | Torque coefficient at sea-level density; scaled the same way |
| `prop.omega_max` | f32 | rad/s | | At full command and nominal voltage |
| `prop.tau_motor` | f32 | s | 0.02-0.04 | First-order motor time constant; autotune identifies it |
| `prop.thrust_expo` | f32 | | 0.0-1.0 | Thrust curve linearization (PX4-style): allocation's model of the curve, thrust_norm = (1-e)·u_esc + e·u_esc² (ICD-004). 1 matches the 7" placeholders' plant (`plant_thrust_curve` = 1). Default 1 (`models/fsw/alloc_params.m`) |
| `prop.plant_thrust_curve` | f64 | | 1.0 | Sim only: the plant's true thrust curve, `thrust_norm = (1-e)·u + e·u²`, `ω_ss = omega_max·sqrt(thrust_norm)`. Kept separate from `thrust_expo` so the FSW's linearization can be tested against a mismatched plant |
| `prop.idle` | f32 | normalized | 0.05 | Minimum armed output |
| `batt.cells` | u8 | | 4 | |
| `batt.capacity_mah` | f32 | mAh | | |
| `batt.v_low`, `batt.v_crit` | f32 | V/cell | 3.5, 3.3 | Failsafe thresholds |

## ESC
| Param | Type | Example | Notes |
|-------|------|---------|-------|
| `esc.protocol` | enum | DSHOT600 | PWM, ONESHOT125, DSHOT150/300/600 |
| `esc.bidir` | bool | true | Bidirectional DShot for RPM |
| `esc.motor_map` | [u8;8] | [0,1,2,3] | Flight-core motor index -> physical output. NUCLEO bench, `MOTOR_MAP` in the board's `board.rs`: F767 [2, 3, 0, 1] (2026-12-05); H723 [1, 2, 3, 0] (FW-2 WP4, ESC pads in Betaflight order) |
| `esc.pwm_min_us`, `esc.pwm_max_us` | u16 | 1000, 2000 | PWM only |
| `esc.pole_pairs` | u8 | 7 | For RPM conversion |

## CONTROL (gains; autotune writes these)
| Param | Type | Notes |
|-------|------|-------|
| `rate.kp`, `rate.ki`, `rate.kd` | [f32;3] | Per axis, acting on normalized torque (ICD-003): per rad/s, per rad, per rad/s². kd acts on the measured rate. 7" defaults [0.19, 0.19, 0.4], [0.6, 0.6, 0.4], [0.0085, 0.0085, 0] (`models/fsw/rate_ctrl_params.m`) |
| `rate.kff` | [f32;3] | Feed-forward on the filtered setpoint derivative, normalized torque per rad/s² (that is, seconds). kff = kd gives the setpoint a D-on-error response. Default [0.0085, 0.0085, 0] |
| `rate.dterm_lpf_hz` | f32 | First-order low-pass on the D-term. Default 100 |
| `rate.ff_lpf_hz` | f32 | First-order low-pass on the feed-forward derivative (the attitude loop updates the setpoint at 500 Hz). Default 50 |
| `rate.ff_max` | f32 | Clamp on the feed-forward term while the attitude loop drives the setpoint, normalized torque. Default 0.15 |
| `rate.i_limit` | [f32;3] | Integrator clamp, normalized torque. Default 0.3 |
| `att.kp` | [f32;3] | Attitude P gain per axis, rad/s per rad of error (ICD-003; the yaw entry also sets the tilt-priority weight `yaw_w` = kp_yaw/kp_roll). 7" default [20, 20, 3] (`models/fsw/att_ctrl_params.m`): 3.3 Hz roll/pitch crossover, 0.46 Hz yaw |
| `att.rate_limit` | [f32;3] | Clamp on the rate setpoint, rad/s, after the yaw feed-forward. Default [3.5, 3.5, 1.5] (angle mode) |
| `pos.kp` | [f32;3] | Position P gain, (m/s) per m, N/E/D. 7" default [1, 1, 1] (`models/fsw/pos_ctrl_params.m`): about 0.16 Hz |
| `pos.vel_kp`, `pos.vel_ki`, `pos.vel_kd` | [f32;3] | Velocity PID (were `vel.*`; one struct with the position gains), m/s² per m/s, per m, per m/s² (kd on the measured `accel_n`). Defaults [5, 5, 5], [1.5, 1.5, 2], [0, 0, 0]: 0.78 Hz crossover, 70° phase margin |
| `pos.vel_d_lpf_hz` | f32 | First-order low-pass on `accel_n` for the D-term. Default 5 |
| `pos.vel_i_limit` | [f32;3] | Velocity integrator clamp, m/s². Default [4, 4, 4] |
| `pos.vel_aw` | f32 | Anti-windup on (1) / off (0, tests only). Default 1 |
| `pos.vel_max_xy`, `pos.vel_max_up`, `pos.vel_max_down` | f32 | Speed limits, m/s: horizontal norm, climb, descent. Default 5, 3, 1.5 |
| `pos.acc_max_xy` | f32 | Horizontal acceleration limit (norm), m/s². Default 5 |
| `pos.tilt_max` | f32 | Thrust-axis tilt limit, rad. Default 35° |
| `pos.hover_thrust` | f32 | Normalized collective that hovers (ICD-003). Default 0.154 (7" placeholders) |
| `pos.thrust_min`, `pos.thrust_max` | f32 | Collective limits. Default 0.05, 0.5 |
| `pos.thrust_proj` | f32 | Scale the collective by the cosine between the commanded and current thrust axis (1) or not (0). Default 0 |
| `filt.gyro_lpf_hz` | f32 | |
| `filt.notch_*` | | Static or RPM-tracking notch settings |

## ESTIMATOR (`est`, stage-1 complementary filters; `models/fsw/estimator_params.m`)
| Param | Type | Unit | Default | Notes |
|-------|------|------|---------|-------|
| `est.kp_acc` | f32 | rad/s | 1.0 | Mahony tilt correction gain |
| `est.kp_mag` | f32 | rad/s | 1.0 | Heading correction gain (mag projected onto the horizontal plane) |
| `est.ki` | f32 | 1/s | 0.05 | Gyro bias integral gain |
| `est.ki_err_max` | f32 | rad | 0.05 | Anti-windup: integrate the bias only while the correction error is below this |
| `est.acc_gps_comp` | bool | | true | Tilt reference from GPS vs IMU velocity change (handles sustained accelerations) |
| `est.acc_ref_fixes` | u8 | | 10 | Window for that comparison, in fixes (1 s at 10 Hz; at most 12 for the 1.28 s buffer with 100 ms latency) |
| `est.acc_ref_max_age_s` | f32 | s | 0.3 | Fall back to the gravity reference without a fresh GPS reference |
| `est.acc_ref_min_mps2` | f32 | m/s² | 0.5 | Use the GPS reference only while GPS shows at least this horizontal acceleration (and not during the post-clip boost) |
| `est.bias_max` | f32 | rad/s | 0.1 | Clamp on the bias estimate |
| `est.acc_gating` | bool | | true | Gravity fallback: down-weight accel when \|f\| is away from g |
| `est.acc_gate` | f32 | | 0.15 | Accel weight 0 at \| \|f\| − g \| ≥ acc_gate·g, linear in between |
| `est.acc_err_gating` | bool | | true | Gravity fallback: down-weight accel when the tilt error it implies is large (held bank while accelerating sideways) |
| `est.acc_err_lo`, `est.acc_err_hi` | f32 | rad | 2°, 5° | Full weight below lo, zero above hi, linear in between (0.34 to 0.86 m/s² of sideways acceleration) |
| `est.acc_err_hold_s` | f32 | s | 0.5 | A large error lasting this long is corrected at full weight anyway (no lockout without GPS) |
| `est.mag_ref_n` | [f32;3] | G | WMM at home | Expected Earth field |
| `est.mag_norm_gate` | f32 | | 0.15 | Reject mag if \| \|m\| − \|ref\| \| > gate·\|ref\| |
| `est.mag_dip_gate` | f32 | rad | 10° | Reject mag if its dip differs from the reference by more |
| `est.boost_kp`, `est.boost_s` | f32 | rad/s, s | 5, 2 | Tilt gain and duration after an IMU clip |
| `est.clip_hold_s` | f32 | s | 1 | att_valid false this long after a clip |
| `est.alt_omega` | f32 | rad/s | 1.5 | Baro + accel altitude filter bandwidth (gains 3ω, 3ω², ω³) |
| `est.hor_tau_p`, `est.hor_tau_v` | f32 | s | 1.0, 0.5 | GPS position / velocity correction time constants |
| `est.gps_delay_comp` | bool | | true | Correct at the fix time (ring buffer of past predictions) |
| `est.gps_max_delay_s` | f32 | s | 0.25 | Older fixes applied without compensation (buffer is 256 ms) |
| `est.mag_timeout_s`, `est.baro_timeout_s` | f32 | s | 0.5, 0.5 | |
| `est.gps_vel_timeout_s`, `est.gps_pos_timeout_s` | f32 | s | 1.0, 2.0 | vel_valid / pos_valid drop after this long without a fix |
| `est.att_std_*`, `est.pos_std_*`, `est.alt_std*` | f32 | | | Uncertainty heuristics (ICD-002) |
| `est.og_*` | f32 | | | Landed-detector thresholds (placeholder) |
| `est.home_source` | u8 | | 0 (models, HIL: 1) | 0: home from GPS on arming; 1: fixed at `est.home_*`, which flight firmware refuses (ICD-002) |
| `est.home_every_arm` | bool | | true | Home from GPS on every arming (true) or only on the first one (false). Rust only |
| `est.home_lat_rad`, `est.home_lon_rad`, `est.home_alt_m` | f64, f64, f32 | rad, m | 0 (models, HIL: the plant's home) | Home when home_source = 1 (alt above the ellipsoid) |

## SENSOR CALIBRATION (`cal.*`, written by `fc-link cal`)
| Param | Type | Unit | Notes |
|---|---|---|---|
| `cal.accel_bias`, `cal.accel_scale` | [f32;3] | m/s², - | Six-side calibration, in the IMU chip's axes: `true = scale · (raw − bias)` per axis |
| `cal.board_level` | [f32;2] | rad | Roll and pitch the board reads with the airframe level. Taken out of gyro and accelerometer, after `board.*_rot` |
| `cal.mag_offset` | [f32;3] | G | Hard iron, in the compass chip's axes |
| `cal.mag_softiron` | [f32;9] | - | Soft iron, row by row: `true = softiron · (raw − offset)`. Scaled so that the result has the strength of `est.mag_ref_n` |

- One IMU and one compass for now, so there is no instance index. The values belong to the chips: calibrate again after changing a module, and the compass also after changing anything magnetic near it.
- The board only applies them (`fc_calib::Correction`, in the IMU and compass tasks of the F767ZI firmware). The samples on the topics and on the link are calibrated (ICD-001). A PC tool finds the values: it undoes the present calibration on the samples it receives (`fc_calib::fit`), fits, and stores the result as parameters. No extra link messages.
- They take effect at the next boot; `fc-link cal` restarts the board itself.
- The gyro bias isn't a parameter. It is measured in the first still second of every boot, which is more accurate than a stored value.
- Not covered: temperature, and the field of the motor currents. The H723ZG firmware applies `cal.*` but can't store it yet ("Storage").
- Bench procedure: `docs/bench-calibration.md`.

## RC
| Param | Type | Notes |
|-------|------|-------|
| `rc.protocol` | enum | CRSF, SBUS, ... |
| `rc.map` | [u8;7] | Channel (1..16) for roll, pitch, yaw, throttle, arm switch, mode switch, nav switch (0 = no nav switch). Default [1..7] (AERT). Sim: `ml.rc_map`. NUCLEO: [1, 2, 4, 3, 5, 7, 8] (EdgeTX AETR, mode switch AUX3, nav switch AUX4) from `fsw/crates/fc-firmware/radio.toml`, which also sets `mode_slots` and `nav_slots` |
| `rc.rates` | struct | Stick-to-rate curves for acro: `ml.acro_rate_max` [600, 600, 400] °/s and `ml.acro_expo` 0.4 per axis |

## MODE LOGIC (`ml`, `models/fsw/mode_logic_params.m`; ICD-003 Mode logic)
| Param | Default | Notes |
|-------|---------|-------|
| `mode_slots` | [2, 3, 4] | Mode for the mode switch low/mid/high (ANGLE, ALT_HOLD, POS_HOLD). Allowed: 1 ACRO, 2, 3, 4, 6 LAND, 8 AUTOTUNE (slot it to tune) |
| `nav_slots` | [0, 4, 5] | Nav switch low/mid/high: 0 = the mode switch decides, else a mode that overrides it (default: off, POS_HOLD, RTL). Allowed: 0, 1, 2, 3, 4, 5 RTL, 6, 8 |
| `rc_deadband`, `rc_smooth_hz` | 0.02, 25 Hz | Stick deadband; two first-order stick low-passes |
| `angle_max`, `yaw_rate_max`, `stick_expo`, `yaw_err_max` | 40°, 1.5 rad/s, 0.3, 0.5 rad | ANGLE tilt at full stick; yaw stick outside ACRO |
| `hover_thrust`, `thr_max` | 0.154, 1.0 | Manual throttle curve 0 → 0, 0.5 → hover, 1 → max; also the hover estimate's start (= `pos.hover_thrust`) |
| `thr_deadband`, `vel_max_up`, `vel_max_down`, `vel_max_xy`, `alt_tilt_max`, `hold_latch_vel` | 0.1, 3, 1.5, 5 m/s, 30°, 0.3 m/s | ALT_HOLD/POS_HOLD stick mapping and brake-then-hold |
| `arm_thr_max`, `arm_tilt_max` | 0.05, 30° | Arming checks |
| `disarm_thr`, `disarm_land_s`, `disarm_preflight_s` | 0.1, 2 s, 10 s | Auto-disarm |
| `land_vz_max`, `land_vxy_max`, `land_rate_max`, `land_thr_frac`, `land_time_s` | 0.3 m/s, 0.5 m/s, 0.5 rad/s, 0.6, 1 s | Land detector |
| `land_contact_s` | 0.2 s | Descent stalled this long: stop steering horizontally |
| `takeoff_thr_frac`, `takeoff_climb_m`, `takeoff_vz` | 0.8, 0.3 m, 0.3 m/s | Takeoff detector |
| `airmode` | 1 | FlightMode bit5 while airborne |
| `land_speed`, `rtl_alt`, `rtl_direct_radius`, `rtl_arrive_radius`, `rtl_arrive_vel`, `rtl_settle_s` | 0.7 m/s, 15 m, 3 m, 1 m, 0.5 m/s, 2 s | LAND and RTL |
| `fs_rc_timeout_s` | 0.5 s | RC bad this long = RC loss |
| `batt_cells`, `batt_v_low`, `batt_v_crit`, `batt_tau_s`, `batt_time_s` | 6, 3.5, 3.3 V/cell, 1 s, 2 s | ICD-005 `batt.*`; low → RTL, critical → LAND |
| `fence_radius`, `fence_alt` | 300 m (0 = off), 120 m | Geofence → RTL |
| `hte_enable`, `hte_tau_s`, `hte_airborne_s`, `hte_acc_max`, `hte_tilt_max`, `hte_min`, `hte_max` | 1, 2 s, 1 s, 2 m/s², 30°, 0.077, 0.31 | Hover-thrust estimator |

## AUTOTUNE (`at`, `models/fsw/autotune_params.m`; ICD-003 Autotune)
| Param | Default | Notes |
|-------|---------|-------|
| `periods` | [333, 222, 154, 100, 62, 40, 25] | Samples per period at 1 kHz: 3, 4.5, 6.5, 10, 16, 25, 40 Hz |
| `amp`, `amp_scale` | [0.06, 0.06, 0.2], [3, 2.2, 1.5, 1, 1, 1, 1] | Sine amplitude, normalized torque, per axis; multiplier per frequency (the loop cancels most of a low-frequency sine). Largest: 0.18 roll/pitch, 0.6 yaw |
| `n_settle`, `n_half`, `n_gap`, `n_wait` | 300, 500, 500, 1000 | Samples: settling, each half of the sum window (both rounded up to whole periods), between axes, quiet flight before the start |
| `stick_quiet`, `thr_quiet`, `rate_quiet`, `tilt_quiet` | 0.05, 0.12, 0.5 rad/s, 15° | Start conditions |
| `stick_abort`, `rate_abort`, `tilt_abort` | 0.3, 6 rad/s, 35° | Abort conditions |
| `u_min`, `spread_max`, `max_retries` | 2e-4, 0.2, 6 | Frequency point checks, retries per axis |
| `tau_min`, `tau_max`, `td_max`, `fit_err_max` | 5 ms, 300 ms, 20 ms, 0.15 | Fit checks |
| `use_d`, `fc_hz`, `pm_target`, `pm_min`, `gm_min_db`, `ki_ratio`, `gain_ratio` | [1, 1, 0], 15 Hz, 54°, 50°, 8 dB, [30, 30, 14], 5 | Gain design |
| `kp0`, `dterm_lpf_hz` | from `rate` | The flying kp (gain bound) and D-term filter (margin prediction) |

## Rust (FW-3)
`fc-params` has one struct per group (`EstParams`, `RateParams`, `AttParams`, `PosParams`, `AllocParams`, `MlParams`), with defaults typed in from the `*_params.m` files (7" quad-X placeholders). The `defaults_match_model_params` tests in `fc-core/tests/*_vectors.rs` load each vector set's params JSON and fail if a Rust default differs from the model's, so the two can't drift silently. Home is the exception: fixed in the models, from GPS in the Rust defaults. On the boards, `fsw/crates/fc-firmware/radio.toml` (build time, `build.rs`) overrides `rc_map` [1, 2, 4, 3, 5, 7, 8], `mode_slots` [2, 2, 1] (ANGLE, ANGLE, ACRO) and `nav_slots` [0, 4, 5]. Everything else is the default. The F767ZI firmware lays the stored parameters on top ("Storage"). The H723ZG firmware takes changes over the link too, but has no storage yet, so they are lost at reset (`fsw/crates/fc-firmware/src/chip/h723.rs`).

## Storage (M7)
On the NUCLEO-F767ZI. Read and changed with `fc-link param` or any other ICD-007 "Parameters" client.

**The table.** `fsw/crates/fc-params/src/table.rs` lists every parameter that can be read, changed and stored, with type, limits and unit. The defaults are the Rust structs' (checked against the models' `*_params.m`) plus the board's own: `radio.toml`, motor map, sensor rotations. A board tells its table to whoever asks, so tools have no copy. Names are permanent: a renamed parameter loses its stored value.

| Difference from the tables above | |
|---|---|
| `pos.hover_thrust` | Also sets mode logic's `hover_thrust`. One quantity, one parameter |
| `prop.kq_over_kt` | Instead of `prop.kq` and `prop.kt`: the flight software only uses the ratio |
| `rc.map`, `batt.cells`, `batt.v_low`, `batt.v_crit`, `batt.tau_s`, `batt.time_s` | The `ml` struct's `rc_map` and `batt_*` |
| Not stored | Nominal steps (`dt`), `g`, `isa_*`: they belong to the firmware. `frame.mass`, `frame.inertia`, `prop.kt`, `prop.omega_max`, `prop.tau_motor`: only the plant uses them. `esc.protocol` and the rest of `esc.*`, `filt.*`, `at.*`: nothing in the firmware reads them yet |

**States.** A written value is *staged*. *Apply* checks the staged set as a whole and hands it to the control task, which restarts the flight core with it between two steps, only while disarmed. *Save* writes the applied set to flash, only while disarmed. `board.*`, `cal.*` and `rc.map` are read once by drivers, so they take effect at the next boot.

**Checks.** Each value has limits. On apply, and again at boot: 4 or more motors and no more than the board has outputs, unit thrust axes, spin directions ±1, `esc.motor_map` a permutation, no RC channel used twice, known modes in the slots, `batt.v_crit` < `batt.v_low`, the hover thrust inside its clamps, a soft-iron matrix that doesn't flatten the field, a geometry that gives a mixer, and `est.home_source` 0 except in HIL builds.

**Flash.** Two 256 KB sectors at the end of the flash (`memory.x`, `PARAMS`). A save appends an image with a CRC behind the last one and never erases, so a power cut during a save leaves the previous set in force. When a sector is full the next save goes to the other one, which was erased at boot. An image holds only what differs from the defaults, under a hash of each name, so firmware updates can add, drop and reorder parameters. The format is in `fsw/crates/fc-params/src/store.rs`. Flashing new firmware keeps the parameters; a full chip erase doesn't.

**If something stored can't be used** (dropped or renamed parameter, value now out of range, a save cut short, a set that fails the checks), the board says so in its log and in `ParamStatus`, flies what is left or the defaults, and **refuses to arm** until the parameters have been looked at and saved again.

## Rules
- The flight core reads parameters at boot and on an explicit "params changed" event while disarmed. No parameter changes affect the control loops while armed: `fsw_autotune` publishes `RateGains`, and the parameter store commits them at disarm while `valid`.
- Every parameter has min, max and unit in one table (`fc-params/src/table.rs`) and its default in one place, the Rust struct, which a test holds against the Simulink init script. Tools get all of it from the board.

## Open items
- [x] Format of the single source of truth (M7): the Rust table above, not a generated file. The MATLAB scripts stay the source for tuning values, guarded by the `defaults_match_model_params` tests. A vehicle's own values travel as a text file (`fc-link param export` / `import`).
- [ ] The limits in the table are first estimates, wide enough for the model vehicles. Tighten them with flight experience.
- [x] Calibration parameters (`cal.*`) and the routines that write them (M7).
- [ ] Compass disturbance from the motor currents: measure it once the ESC and motors run.
- [ ] Reference airframe for the plant model until the real frame is chosen. The vehicle is a 7" quad-X (2026-10-28). Placeholder set: `plant_params('7in')` and `propulsion_params('quad_x_7in')`: 1.0 kg on 6S, motors 0.11 m off each axis, inertia [7e-3, 7e-3, 13e-3] kg·m², kt 3.0e-6, kq 5.4e-8, omega_max 2300 rad/s, tau_motor 0.045 s. The defaults (and the examples in this ICD) are still the 5" set that models 1 to 5 were verified with; switch them, and refresh those tests' expected values, when the real frame is weighed and thrust-stand data exists.
