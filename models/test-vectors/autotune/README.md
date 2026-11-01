# fsw_autotune back-to-back vectors

The oracle for the Rust port of the rate-loop autotune (`models/fsw/autotune_step.m`, `autotune_fit.m`, `autotune_design.m`, crate module `autotune`). One run gives the autotune's inputs, one row per 1 kHz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `tune_demand_out.csv`, `tune_gains.csv` and `tune_status.csv` exactly in their integer and boolean columns and to single-precision tolerance in the float columns, from the five input files and `tune_at_params.json`, starting from `autotune_state_init.m`.

Written by `test_fsw_autotune` test 8 (`models/fsw/run_fsw_autotune_tests.m`). Regenerate them after any autotune change, together with the port. On this run the model and `autotune_step.m` were identical, and single vs double within 2.2e-7.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `tune` | Default parameters. Armed and airborne in mode 8 throughout, except where noted, on a linear plant (K 500, 500, 44; tau 45 ms; delay 2 ms) with a PID on it and 1e-3 rad/s of gyro noise. A torque bump at 2.1 s makes the first point fly again (one retry). The tune finishes, mode 3 at 41-41.5 s takes it to idle, it waits again in mode 8, a second run starts, and a 0.5 pitch stick at 43.5 s aborts it (reason 2) | 45 s (45000 steps) |

States 0 to 4 all appear. The feedback in the recorded inputs is from the linear loop's first pass (before the mode and stick edits), so the `vehicle_state` and `alloc_log_prev` columns are a script, not a closed loop, after 41 s.

## Files
| File | Contents |
|------|----------|
| `tune.mat` | Everything below as MATLAB structs, plus `at` (parameters) |
| `tune_demand.csv` | Input, ICD-003 TorqueThrustDemand from the rate controller |
| `tune_vehicle_state.csv` | Input, ICD-002 VehicleState: only the fields autotune reads (the model got zeros for the rest) |
| `tune_flight_mode.csv` | Input, ICD-003 FlightMode: only `mode` and `armed` |
| `tune_ml_status.csv` | Input, ModeLogicStatus: only `landed` and `sticks` |
| `tune_alloc_log_prev.csv` | Input, AllocLog of the previous step: only `achieved` |
| `tune_demand_out.csv` | Expected output, ICD-003 TorqueThrustDemand with the excitation |
| `tune_gains.csv` | Expected output, RateGains |
| `tune_status.csv` | Expected output, AutotuneStatus |
| `tune_at_params.json` | Parameters (`at`) as doubles |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, and so on: `q_nb` scalar first, `sticks` roll, pitch, yaw, throttle, `achieved` thrust, roll, pitch, yaw. Integers and booleans are exact (booleans are 0/1). Every other field is f32, written with 9 significant digits, which round-trips an f32 exactly. Units: µs for `t_us`, SI everywhere else (ICD-000); `pm_pred` is in rad, `gm_pred` in dB, `fc_pred` in Hz.
