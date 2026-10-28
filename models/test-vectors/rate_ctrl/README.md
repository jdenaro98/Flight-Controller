# fsw_rate_ctrl back-to-back vectors

The oracle for the Rust port of the rate controller (`models/fsw/rate_ctrl_step.m`, `control::rate`). One run gives the controller's inputs, one row per 1 kHz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `random_demand.csv` and `random_status.csv` from the four input files and `random_rate_params.json`, starting from `rate_ctrl_state_init.m`, to single-precision tolerance.

Written by `test_fsw_rate_ctrl` test 8 (`models/fsw/run_fsw_rate_ctrl_tests.m`). Regenerate them after any controller change, together with the port.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `random` | Random-walk measured rates, setpoint steps every 250 ms plus 3/5/7 Hz sines, thrust 0.1 to 0.5. Disarmed 3.0 to 3.5 s, rate control disabled 5.0 to 5.5 s, integrators frozen (flags bit4) 7 to 8 s, allocation saturation flags on in random 100 ms blocks (about 20%), one NaN in `rate_b` (pitch) at t = 4.000 s | 10 s (10001 steps) |

The inputs are not a flight: they are chosen to drive every branch of the step (gating, reset, NaN guard, anti-windup freeze and unwind, output clamp).

## Files
| File | Contents |
|------|----------|
| `random.mat` | Everything below as MATLAB structs, plus `rate` (parameters) |
| `random_rate_sp.csv` | Input, ICD-003 RateSetpoint |
| `random_vehicle_state.csv` | Input, ICD-002 VehicleState: only `t_us` and `rate_b` (the fields the controller reads) |
| `random_flight_mode.csv` | Input, ICD-003 FlightMode |
| `random_alloc_status.csv` | Input, ICD-003 AllocationStatus (the controller treats each row as the previous step's allocation result) |
| `random_demand.csv` | Expected output, ICD-003 TorqueThrustDemand |
| `random_status.csv` | Expected output, RateCtrlStatus (P, I, D, FF terms; frozen, clamped and active flags; non-finite input count) |
| `random_rate_params.json` | Controller parameters (`rate`, ICD-005), as doubles |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, ... (roll, pitch, yaw; `saturated_3` is thrust). Integers and booleans are exact (booleans 0/1); every other field is f32 and is written with 9 significant digits, which round-trips an f32 exactly. The NaN input is written as `NaN`. Units: µs for `t_us`, rad/s for rates, normalized for torque and thrust.

| Stream | Columns |
|--------|---------|
| rate_sp | `t_us, rate_b_sp_0..2, thrust` |
| vehicle_state | `t_us, rate_b_0..2` |
| flight_mode | `t_us, mode, armed, flags, failsafe_reason` |
| alloc_status | `t_us, saturated_0..3` |
| demand | `t_us, torque_b_0..2, thrust` |
| status | `t_us, p_0..2, i_0..2, d_0..2, ff_0..2, frozen_0..2, clamped_0..2, active, nonfinite_count` |
