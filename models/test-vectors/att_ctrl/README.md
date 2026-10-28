# fsw_attitude_ctrl back-to-back vectors

The oracle for the Rust port of the attitude controller (`models/fsw/att_ctrl_step.m`, `control::attitude`). One run gives the controller's inputs, one row per 500 Hz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `random_rate_sp.csv` and `random_status.csv` from the three input files and `random_att_params.json`, starting from `nonfinite_count` = 0, to single-precision tolerance (the gain of 20 amplifies rounding, so compare rates to about 2e-5 rad/s).

Written by `test_fsw_attitude_ctrl` test 7 (`models/fsw/run_fsw_attitude_ctrl_tests.m`). Regenerate them after any controller change, together with the port.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `random` | Wandering attitude (roll/pitch up to about 30°, yaw free), setpoint steps every 250 ms with errors up to 180° (about 30% given as −q), short stretches of small errors around the current attitude, a big combined roll/pitch/yaw step at 1.0 s, yaw feed-forward 0.5 rad/s at 0.3 Hz, thrust 0.1 to 0.5. Disarmed 3.0 to 3.5 s, attitude control disabled (flags = 1) 5.0 to 5.5 s, a 180° tilt error (setpoint [0,1,0,0], attitude level) 6.0 to 6.2 s, a NaN in `q_nb` at 4.000 s and an all-zero `q_nb_sp` at 4.500 s | 10 s (5001 steps) |

The inputs are not a flight: they are chosen to drive every branch of the step (gating, the non-finite guard, the 180° tilt fallback, the shortest-path sign flips, the rate clamp).

## Files
| File | Contents |
|------|----------|
| `random.mat` | Everything below as MATLAB structs, plus `att` (parameters) |
| `random_att_sp.csv` | Input, ICD-003 AttitudeSetpoint |
| `random_vehicle_state.csv` | Input, ICD-002 VehicleState: only `t_us` and `q_nb` (the fields the controller reads) |
| `random_flight_mode.csv` | Input, ICD-003 FlightMode |
| `random_rate_sp.csv` | Expected output, ICD-003 RateSetpoint |
| `random_status.csv` | Expected output, AttCtrlStatus (attitude error `err_b` = 2·vec(q_e) after the tilt-priority blend, rate-limit flags, active, non-finite input count) |
| `random_att_params.json` | Controller parameters (`att`, ICD-005), as doubles |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, ... (roll, pitch, yaw; quaternions w, x, y, z). Integers and booleans are exact (booleans 0/1); every other field is f32 and is written with 9 significant digits, which round-trips an f32 exactly. The NaN input is written as `NaN`. Units: µs for `t_us`, rad/s for rates, rad for `err_b`, normalized for thrust.

| Stream | Columns |
|--------|---------|
| att_sp | `t_us, q_nb_sp_0..3, yaw_rate_ff, thrust` |
| vehicle_state | `t_us, q_nb_0..3` |
| flight_mode | `t_us, mode, armed, flags, failsafe_reason` |
| rate_sp | `t_us, rate_b_sp_0..2, thrust` |
| status | `t_us, err_b_0..2, limited_0..2, active, nonfinite_count` |
