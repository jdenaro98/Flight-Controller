# fsw_allocation back-to-back vectors

The oracle for the Rust port of control allocation (`models/fsw/alloc_init.m` and `models/fsw/alloc_step.m`, crate module `allocation`). One run gives the allocation's inputs, one row per 1 kHz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `random_actuator_cmd.csv`, `random_alloc_status.csv` and `random_log.csv` from the two input files and `random_alloc_params.json`, starting from `alloc_state_init.m`, to single-precision tolerance. Its `init` is correct when it rebuilds `B`, `M` and `tn_min` in the JSON from the geometry fields in the same file.

Written by `test_fsw_allocation` test 8 (`models/fsw/run_fsw_allocation_tests.m`). Regenerate them after any allocation change, together with the port. The model matched `alloc_step.m` exactly (difference 0) on this run.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `random` | 7" quad-X placeholders (`alloc_params()`). Thrust is a slow sine plus filtered noise, from about −0.15 to 0.85 (below-idle excursions included); torque steps every 200 ms between −0.6 and +0.6 per axis plus 2/3/5 Hz sines. Airmode (flags bit5) on from 1.5 to 3 s of every 3 s. Disarmed from 3.0 to 3.5 s, NaN thrust at t = 4.000 s, Inf yaw torque at t = 6.000 s | 10 s (10001 steps) |

The inputs are not a flight. They are chosen to drive every branch of the step: gating and reset, the non-finite hold, collective clamping, roll/pitch and yaw scaling with and without airmode, and the collective shift. Roll is saturated on about 37% of the steps and yaw on about 64%.

## Files
| File | Contents |
|------|----------|
| `random.mat` | Everything below as MATLAB structs, plus `alloc` (parameters) |
| `random_demand.csv` | Input, ICD-003 TorqueThrustDemand |
| `random_flight_mode.csv` | Input, ICD-003 FlightMode (allocation reads `armed` and `flags` bit5) |
| `random_actuator_cmd.csv` | Expected output, ICD-004 ActuatorCommand |
| `random_alloc_status.csv` | Expected output, ICD-003 AllocationStatus |
| `random_log.csv` | Expected output, AllocLog (per-motor thrust_norm, delivered thrust and torque, desaturation scales, collective shift, airmode and active flags, non-finite input count) |
| `random_alloc_params.json` | Parameters (`alloc`, from ICD-005 `frame.*` and `prop.*`) as doubles. Matrices are arrays of rows: `motor_pos_b` and `motor_axis_b` 3x8, `B` 4x8, `M` 8x4. `active` is 0/1 |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, and so on. `torque_b` is roll, pitch, yaw. `motor` and `thrust_norm` are motor slots 0..7 in ICD-005 order. `saturated` is roll, pitch, yaw, thrust. `achieved` is thrust, roll, pitch, yaw. Integers and booleans are exact (booleans are 0/1). Every other field is f32, written with 9 significant digits, which round-trips an f32 exactly. The non-finite inputs are written as `NaN` and `Inf`. Units: µs for `t_us`. Everything else is normalized (ICD-003 normalized torque and thrust, ICD-004 command 0..1).

| Stream | Columns |
|--------|---------|
| demand | `t_us, torque_b_0..2, thrust` |
| flight_mode | `t_us, mode, armed, flags, failsafe_reason` |
| actuator_cmd | `t_us, motor_0..7, num_motors, armed` |
| alloc_status | `t_us, saturated_0..3` |
| log | `t_us, thrust_norm_0..7, achieved_0..3, rp_scale, yaw_scale, thrust_shift, airmode, active, nonfinite_count` |
