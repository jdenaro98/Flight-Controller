# fsw_pos_ctrl back-to-back vectors

The oracle for the Rust port of the position controller (`models/fsw/pos_ctrl_step.m`, `control::position`). One run gives the controller's inputs, one row per 50 Hz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `random_att_sp.csv` and `random_status.csv` from the three input files and `random_pos_params.json`, starting from the initial state in `models/fsw/pos_ctrl_state_init.m` (not initialized, integrator zero), to single-precision tolerance (about 1e-6 on quaternions and thrust, more on `acc_sp` and `integ`, which run to tens of m/s²).

Written by `test_fsw_pos_ctrl` test 7 (`models/fsw/run_fsw_pos_ctrl_tests.m`). Regenerate them after any controller change, together with the port.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `random` | Wandering state (position about ±1 m around [0, 0, −10], velocity ±0.5 m/s, acceleration ±2 m/s², roll/pitch up to 0.3 rad, heading free), setpoint steps every 1 s with about 25% of the position axes NaN and some velocity feed-forwards NaN, an acceleration feed-forward at 0.2-0.4 Hz (NaN 4-6 s, and 20/20/−30 m/s² at 9-10 s to hit the tilt and thrust limits), heading setpoints with NaN (hold) stretches at 2-5 s and 12-15 s, yaw rate 0.5 rad/s at 0.25 Hz. Disarmed 3.0 to 3.5 s, velocity control off (flags = 3) 5.5 to 6.0 s, position control off (flags = 7) 6.5 to 7.0 s, integrators frozen (flags = 31) 10 to 11 s; `pos_valid` false 13-14 s, `vel_valid` false 13.5-14.5 s, `alt_valid` false 16-16.5 s. Mode logic's `hover_thrust` NaN (parameter) except 0.17 at 15-18 s and 0.9 (out of range, parameter used) at 18-19 s (added 2026-10-30). Three rejected steps: pos and vel both NaN on E at 7.00 s, an Inf in `vel_n` at 8.00 s, a NaN in `VehicleState.pos_n` at 11.00 s | 20 s (1001 steps) |

The inputs are not a flight: they are chosen to drive every branch of the step (gating, the setpoint and validity rules, the non-finite guard, the heading hold, the limits and the anti-windup freeze). About half the steps hit an acceleration limit.

## Files
| File | Contents |
|------|----------|
| `random.mat` | Everything below as MATLAB structs, plus `pos` (parameters) |
| `random_pos_sp.csv` | Input, ICD-003 PositionSetpoint |
| `random_vehicle_state.csv` | Input, ICD-002 VehicleState: only the fields the controller reads |
| `random_flight_mode.csv` | Input, ICD-003 FlightMode |
| `random_att_sp.csv` | Expected output, ICD-003 AttitudeSetpoint |
| `random_status.csv` | Expected output, PosCtrlStatus (velocity and acceleration setpoints, integrator, flags, tilt, active, non-finite input count) |
| `random_pos_params.json` | Controller parameters (`pos`, ICD-005), as doubles |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, ... (N, E, D; quaternions w, x, y, z). Integers and booleans are exact (booleans 0/1); every other field is f32 and is written with 9 significant digits, which round-trips an f32 exactly. NaN and Inf inputs are written as `NaN` and `Inf`. Units: µs for `t_us`, m, m/s, m/s², rad, rad/s, normalized for thrust.

| Stream | Columns |
|--------|---------|
| pos_sp | `t_us, pos_n_0..2, vel_n_0..2, accel_n_0..2, yaw_rad, yaw_rate, hover_thrust` |
| vehicle_state | `t_us, q_nb_0..3, pos_n_0..2, vel_n_0..2, accel_n_0..2, pos_valid, vel_valid, alt_valid` |
| flight_mode | `t_us, mode, armed, flags, failsafe_reason` |
| att_sp | `t_us, q_nb_sp_0..3, yaw_rate_ff, thrust` |
| status | `t_us, vel_sp_0..2, acc_sp_0..2, integ_0..2, pos_ctrl_0..2, vel_limited_0..2, acc_limited_0..2, frozen_0..2, degraded_0..2, tilt_rad, active, nonfinite_count` |
