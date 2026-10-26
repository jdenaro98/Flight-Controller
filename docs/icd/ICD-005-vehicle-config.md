# ICD-005 Vehicle and Board Configuration

Status: draft v0.1
Producer: parameter storage (target) / data dictionary or init script (sim)
Consumer: allocation, controllers, estimator, drivers, plant and sensor models (sim)

This is where "swap the hardware" happens. Sim and target load the same parameter set; a ground tool (later) reads and writes it. Parameters are grouped; names are `GROUP_NAME` in the ground tool and `group.name` in Rust/Simulink.

## BOARD (which board, how sensors are mounted)
| Param | Type | Unit | Example | Notes |
|-------|------|------|---------|-------|
| `board.rot_b_brd` | enum or [f32;4] | | `ROT_NONE` | Board-to-body rotation (common 90° steps as enum, quaternion for custom) |
| `board.imu_rot` | enum | | | Sensor-to-board rotation per IMU instance, from the board definition |
| `board.mag_rot` | enum | | | Per mag instance (external mags often rotated). For a mag on the GPS mast this is relative to the body, not the board |
| `board.imu_pos_b` | [f32;3] | m | [0,0,0] | IMU position relative to the CG, body frame (lever arm) |
| `board.imu_bus` | struct | | SPI1, CS=PA4, INT=PC4 | Board definition data, not tuned by the user |

## FRAME (geometry and mass)
| Param | Type | Unit | Example (5" quad-X) | Notes |
|-------|------|------|---------------------|-------|
| `frame.mass` | f32 | kg | 0.65 | |
| `frame.inertia` | [f32;3] | kg·m² | [3e-3, 3e-3, 5e-3] | Diagonal to start; autotune refines the effective value |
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

The sim parameter sets live in `models/plant/propulsion_params.m` (`'quad_x'`, `'hex_x'`).

## PROPULSION (motor + prop + battery)
| Param | Type | Unit | Example | Notes |
|-------|------|------|---------|-------|
| `prop.kt` | f32 | N/(rad/s)² | | Thrust coefficient at sea-level density (ρ = 1.225); the plant scales thrust by ρ/1.225 |
| `prop.kq` | f32 | N·m/(rad/s)² | | Torque coefficient at sea-level density; scaled the same way |
| `prop.omega_max` | f32 | rad/s | | At full command and nominal voltage |
| `prop.tau_motor` | f32 | s | 0.02-0.04 | First-order motor time constant; autotune identifies it |
| `prop.thrust_expo` | f32 | | 0.0-1.0 | Thrust curve linearization (PX4-style) |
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
| `esc.motor_map` | [u8;8] | [0,1,2,3] | Flight-core motor index -> physical output |
| `esc.pwm_min_us`, `esc.pwm_max_us` | u16 | 1000, 2000 | PWM only |
| `esc.pole_pairs` | u8 | 7 | For RPM conversion |

## CONTROL (gains; autotune writes these)
| Param | Type | Notes |
|-------|------|-------|
| `rate.kp`, `rate.ki`, `rate.kd`, `rate.kff` | [f32;3] | Per axis, acting on normalized torque (ICD-003) |
| `rate.dterm_lpf_hz` | f32 | |
| `rate.i_limit` | [f32;3] | |
| `att.kp` | [f32;3] | |
| `att.rate_limit` | [f32;3] | rad/s |
| `pos.kp`, `vel.kp`, `vel.ki`, `vel.kd` | [f32;3] | |
| `filt.gyro_lpf_hz` | f32 | |
| `filt.notch_*` | | Static or RPM-tracking notch settings |

## SENSOR CALIBRATION (written by calibration routines)
| Param | Type | Notes |
|-------|------|-------|
| `cal.gyro_bias[i]` | [f32;3] | Static bias per IMU |
| `cal.accel_bias[i]`, `cal.accel_scale[i]` | [f32;3] | Six-position calibration |
| `cal.mag_offset[i]` | [f32;3] | Hard iron |
| `cal.mag_softiron[i]` | [f32;9] | Soft iron matrix |
| `cal.board_level` | [f32;2] | Roll/pitch trim, rad |

## RC
| Param | Type | Notes |
|-------|------|-------|
| `rc.protocol` | enum | CRSF, SBUS, ... |
| `rc.map` | [u8;4+] | Which channel is roll/pitch/yaw/throttle/arm/mode |
| `rc.rates` | struct | Stick-to-rate curves for acro (max rate, expo) |

## Rules
- The flight core reads parameters at boot and on an explicit "params changed" event while disarmed. No parameter changes affect the control loops while armed except gains during autotune.
- Every parameter has default, min, max and units in a single source-of-truth table (later: one TOML/YAML file that generates the Rust struct, the Simulink init script and the ground-tool metadata).

## Open items
- [ ] Format of the single source-of-truth parameter file and the generator for Rust + MATLAB.
- [ ] Reference airframe for the plant model until the real frame is chosen.
