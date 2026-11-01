# fsw_estimator back-to-back vectors

The oracle for the Rust port of the stage-1 estimator (`models/fsw/estimator_step.m`). Each run gives the estimator's inputs exactly as it saw them, one row per 1 kHz step, and the outputs the Simulink model produced from them. A port is correct when it reproduces `<run>_vehicle_state.csv` from the four input files and `<run>_est_params.json`, starting from `estimator_state_init.m`, to single-precision tolerance.

Written by `test_fsw_estimator` test 13 (`models/fsw/run_fsw_estimator_tests.m`). Regenerate them after any estimator change, together with the port.

## Runs
| Run | What happens | Length |
|-----|--------------|--------|
| `hover` | On the ground for 1 s (disarmed), take off at 2 s, climb to 10 m by 7 s, hover. Realistic sensors | first 30 s |
| `aggressive` | Same take-off, then from 12 s 8 m position steps every 3 s at 6 m/s² (tilts to ~30°). Realistic sensors | first 30 s |

The full `aggressive` run continues with ±200 dps rate doublets from 38 s; the vectors cover the first 30 s to keep the files small. "Realistic sensors" are the `sensor_params` defaults with the accelerometer calibrated (10% residual bias and cross-axis).

## Files per run
| File | Contents |
|------|----------|
| `<run>.mat` | Everything below as MATLAB structs, plus `truth` (PlantTruth) and `est` (parameters) |
| `<run>_imu.csv` | Estimator input, ICD-001 ImuSample |
| `<run>_mag.csv` | Estimator input, ICD-001 MagSample (held between 100 Hz samples) |
| `<run>_baro.csv` | Estimator input, ICD-001 BaroSample (held between 50 Hz samples) |
| `<run>_gps.csv` | Estimator input, ICD-001 GpsFix (held between 10 Hz fixes) |
| `<run>_vehicle_state.csv` | Expected output, ICD-002 VehicleState |
| `<run>_home_position.csv` | Expected output, ICD-002 HomePosition |
| `<run>_est_params.json` | Estimator parameters (`est`, ICD-005), as doubles; booleans as 0/1 |

Row k of every CSV is 1 kHz step k (t = k ms). The slow sensors repeat their last message until a new one arrives; the estimator detects a new sample by `t_us` changing with `valid` set, so a port must do the same.

## Columns
Column names are the ICD field names. Vector fields are split as `<field>_0`, `<field>_1`, ... in x, y, z order (quaternions w, x, y, z). Integers and booleans are exact; `lat_rad`/`lon_rad` (f64) have 17 significant digits; every other field is f32 in the ICD and is written with 9 significant digits, which round-trips an f32 exactly. Units are the ICD units: µs for `t_us`, rad, rad/s, m/s², m, m/s, G, Pa, °C. Booleans are 0/1. `lat_rad` and `lon_rad` are f64.

| Stream | Columns |
|--------|---------|
| imu | `t_us, gyro_b_0..2, accel_b_0..2, gyro_raw_b_0..2, temp_c, clip_count, valid, instance` |
| mag | `t_us, field_b_0..2, valid, instance` |
| baro | `t_us, pressure_pa, temp_c, valid` |
| gps | `t_us, lat_rad, lon_rad, alt_m, vel_n_0..2, h_acc_m, v_acc_m, s_acc_mps, num_sats, fix_type, valid` |
| vehicle_state | `t_us, q_nb_0..3, rate_b_0..2, ang_accel_b_0..2, accel_n_0..2, vel_n_0..2, pos_n_0..2, gyro_bias_b_0..2, att_valid, vel_valid, pos_valid, alt_valid, att_std_rad, pos_std_m_0..2, on_ground` |
| home_position | `t_us, lat_rad, lon_rad, alt_m, valid` |
