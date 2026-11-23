# fsw_mode_logic back-to-back vectors

The oracle for the Rust port of the flight mode logic (`models/fsw/mode_logic_step.m`, crate module `modes`). One run gives the mode logic's inputs, one row per 500 Hz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `random_flight_mode.csv` and `random_status.csv` exactly in their integer and boolean columns, and `random_pos_sp.csv`, `random_att_sp.csv`, `random_rate_sp.csv` and the float status columns to single-precision tolerance, from the four input files and `random_ml_params.json`, starting from `mode_logic_state_init.m`.

Written by `test_fsw_mode_logic` test 9 (`models/fsw/run_fsw_mode_logic_tests.m`). Regenerate them after any mode logic change, together with the port. On this run the model and `mode_logic_step.m` gave identical modes and flags, values within 1.2e-6.

## Run
| Run | What happens | Length |
|-----|--------------|--------|
| `random` | Default parameters except `mode_slots` = [1, 3, 4] (ACRO on switch low, so the vectors cover it). A scripted flight with a synthetic state: arm at 2 s, ALT_HOLD climb from 3 s, mode switch moves between ALT_HOLD, POS_HOLD and ACRO, nav switch high (RTL) 9-10 s, RC glitch 12.0-12.2 s (ridden through), position invalid 14-16 s and altitude 15-15.5 s (degradation to ALT_HOLD and ANGLE), attitude invalid 17-17.2 s, RC loss 20-21.5 s while position is invalid (FAILSAFE), switch moved at 23 s (released), low battery from 25 s (RTL), critical from 28 s (LAND), descent to the ground 30-36 s (landing detected, auto-disarm), kill switch at 38 s, a refused re-arm with the throttle up at 39 s. Non-finite inputs: NaN quaternion at 18.000 s, NaN pitch channel at 19.000 s, NaN voltage at 26.000 s, NaN feedback thrust at 27.000 s | 40 s (20001 steps) |

The state is not a flight: positions and velocities are synthetic, consistent enough for the logic (takeoff and landing detection, latches, RTL phases). Every mode 0 to 7 and failsafe reasons 0 to 3 appear.

## Files
| File | Contents |
|------|----------|
| `random.mat` | Everything below as MATLAB structs, plus `ml` (parameters) |
| `random_rc.csv` | Input, ICD-001 RcInput |
| `random_vehicle_state.csv` | Input, ICD-002 VehicleState: only the fields mode logic reads (the model got zeros for the rest) |
| `random_battery.csv` | Input, ICD-001 BatteryStatus |
| `random_demand_prev.csv` | Input, ICD-003 TorqueThrustDemand of the previous step (only `thrust` is read) |
| `random_flight_mode.csv` | Expected output, ICD-003 FlightMode |
| `random_pos_sp.csv` | Expected output, ICD-003 PositionSetpoint |
| `random_att_sp.csv` | Expected output, ICD-003 AttitudeSetpoint |
| `random_rate_sp.csv` | Expected output, ICD-003 RateSetpoint |
| `random_status.csv` | Expected output, ModeLogicStatus |
| `random_ml_params.json` | Parameters (`ml`) as doubles. `rc_map` channels are 1-based (MATLAB); subtract 1 for a 0-based Rust array |

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, and so on: `channels_0..15` (channel 1 is `channels_0`), `q_nb` scalar first, `sticks` roll, pitch, yaw, throttle. Integers and booleans are exact (booleans are 0/1). Every other field is f32, written with 9 significant digits, which round-trips an f32 exactly. NaN means "not given" in the setpoints (ICD-003) and is written as `NaN`. Units: µs for `t_us`, SI everywhere else (ICD-000).

| Stream | Columns |
|--------|---------|
| rc | `t_us, channels_0..15, rssi, failsafe, valid` |
| vehicle_state | `t_us, q_nb_0..3, rate_b_0..2, accel_n_0..2, vel_n_0..2, pos_n_0..2, att_valid, vel_valid, pos_valid, alt_valid` |
| battery | `t_us, voltage_v, current_a, valid` |
| demand_prev | `t_us, torque_b_0..2, thrust` |
| flight_mode | `t_us, mode, armed, flags, failsafe_reason` |
| pos_sp | `t_us, pos_n_0..2, vel_n_0..2, accel_n_0..2, yaw_rad, yaw_rate, hover_thrust` |
| att_sp | `t_us, q_nb_sp_0..3, yaw_rate_ff, thrust` |
| rate_sp | `t_us, rate_b_sp_0..2, thrust` |
| status | `t_us, mode_requested, rc_ok, rc_lost, arm_checks, landed, batt_v_cell, batt_low, batt_crit, hover_thrust, xy_hold, z_hold, rtl_phase, sticks_0..3, nonfinite_count` |
