# harness_closed_loop whole-chain vectors

The boundary of the whole flight core, as flown in closed loop: what goes in (ICD-001 sensors, RC, battery) and what comes out (ICD-004 `ActuatorCommand`, ICD-003 `FlightMode`). This is the check for the Rust core as one unit before closed-loop SIL (M5), after the per-model vectors in the folders beside this one.

Written by `harness_closed_loop` test 9 (`models/harness/run_harness_closed_loop_tests.m`). Regenerate them after any FSW change.

## Runs
| Run | What happens | Length |
|-----|--------------|--------|
| `quad_est` | Standard mission (`closed_loop_mission.m`), `closed_loop_params('quad_x_7in')`, on `fsw_estimator`, every sensor error on | 72 s |
| `hex_est` | The same sticks, `closed_loop_params('hex_x_7in')` | 72 s |

## Files
`<run>` is `quad_est` or `hex_est`.

| File | Contents | Rate |
|------|----------|------|
| `<run>.mat` | Everything below as MATLAB structs, plus `cfg` (every parameter set) | |
| `<run>_fsw_params.json` | The flight software's parameter sets (`est`, `rate`, `att`, `pos`, `ml`, `alloc`) from `cfg`, as JSON (added 2026-11-16 for the Rust replay) | |
| `<run>_imu.csv`, `_mag.csv`, `_baro.csv`, `_gps.csv` | Input, ICD-001, as the estimator receives them: sampled at 1 kHz, so a slower sensor's row repeats until its `t_us` changes | 1 kHz |
| `<run>_rc.csv`, `_battery.csv` | Input, ICD-001, as mode logic receives them | 500 Hz |
| `<run>_flight_mode.csv` | Expected output, ICD-003 FlightMode | 500 Hz |
| `<run>_actuator_cmd.csv` | Expected output, ICD-004 ActuatorCommand | 1 kHz |

## Tolerances
Replay the inputs through the core, open loop. Modes and flags should match on every step. The motor commands depend on the order the tasks run in within a step and on when each rate transition picks up a new value, which here is Simulink's order (non-deterministic rate transitions, as a real scheduler's latest-value queues are). So this is not an exact oracle like the per-model vectors: expect differences of a step or two around events, and match the scheduler's order first if they are larger.

## Columns
Column names are the bus field names. Vector fields are split as `<field>_0`, `<field>_1`, and so on. Integers and booleans are exact (booleans are 0/1). Every other field is f32 (9 significant digits, which round-trips an f32) or f64 (`lat_rad`, `lon_rad`: 17 digits; until 2026-11-16 they were written with 9, which is 6 cm of position). Units: µs for `t_us`, SI everywhere else (ICD-000).
