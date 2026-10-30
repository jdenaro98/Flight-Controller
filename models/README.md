# Models

Simulink models of the vehicle, its environment and sensors (simulation side), and the flight-software algorithms that get ported to Rust (FSW side). Every model is generated from a build script, so the script, not the diagram, is the source.

## Toolchain

Developed and tested with **MATLAB/Simulink R2026b** (macOS, Apple silicon). Nothing relies on R2026b-only features that we know of, so recent releases (R2024b or later) should work, but only R2026b is tested.

| Product | Needed for | Required? |
|---------|-----------|-----------|
| MATLAB | Everything | Required |
| Simulink | Every model and test (MATLAB Function blocks are part of Simulink; no Stateflow license needed) | Required |
| Simulink Coder | `fsw_estimator` test 12, `fsw_rate_ctrl` test 14, `fsw_attitude_ctrl` test 12, `fsw_pos_ctrl` test 17, `fsw_allocation` test 12 and `fsw_mode_logic` test 18: code generation check (GRT target, reusable function, Cortex-M hardware settings). The tests skip that part without the license | Optional |
| Embedded Coder | ERT code generation for the `fsw_*` models. The build scripts pick ERT when it is licensed, GRT otherwise | Optional |
| Aerospace Toolbox | Regenerating the hard-coded WMM field (`wrldmagm`) and geoid height (`geoidheight`) in `plant/environment_params.m` when the home location changes, and the `plant_environment` test 3 cross-check (skipped without the license) | Optional |

This list comes from `matlab.codetools.requiredFilesAndProducts` over each model's build script, test file and `.slx` (MATLAB + Simulink for all of them; Aerospace Toolbox only through the guarded test-3 check), plus the products the scan can't see (`slbuild`). The flight-software algorithm files (`fsw/estimator_step.m` and what it calls) need only base MATLAB.

The MATLAB MCP server used during development is an optional aid, not a dependency.

## Layout

| Folder | Contents |
|--------|----------|
| `common/` | `define_buses.m`: every Simulink bus (ICD-001/002/003/004/006) |
| `lib/` | Shared MATLAB functions used by the models and tests: `quat/`, `geometry/` (motor wrench, mounting rotations), `atmosphere/` (ISA), `geodesy/` (NED/ECEF/LLA) |
| `plant/` | `plant_6dof` (rigid body), `plant_propulsion` (ESC, motors, props), `plant_environment` (gravity, atmosphere, mag field, wind) |
| `sensors/` | `sensor_models`: truth to ICD-001 sensor messages (ICM-42688-P, QMC5883, BMP388, u-blox M10) |
| `fsw/` | Flight software: `fsw_estimator` (stage-1 complementary estimator), `fsw_rate_ctrl` (body-rate PID, ICD-003), `fsw_attitude_ctrl` (tilt-priority attitude P, ICD-003, 500 Hz), `fsw_pos_ctrl` (position P + velocity PID, ICD-003, 50 Hz), `fsw_allocation` (torque/thrust demand to motor commands, ICD-003 to ICD-004, airmode), `fsw_mode_logic` (arming, flight modes, failsafes, stick shaping, land detector, hover-thrust estimate, ICD-003, 500 Hz). Single precision, 1 kHz unless noted, codegen-friendly; the `.m` files are the Rust port source |
| `test-vectors/` | Data exported by the tests for the Rust side to replay |

## Paths

Run once per MATLAB session (every build script, test and model load callback also does it):

```matlab
addpath('models'); setup_model_paths();
```

## Building the models

Each model is rebuilt from scratch by its script; run it after editing the script:

| Model | Build script | Parameters |
|-------|--------------|------------|
| `plant_6dof` | `plant/build_plant_6dof.m` | `plant/plant_params.m` (`veh`) |
| `plant_propulsion` | `plant/build_plant_propulsion.m` | `plant/propulsion_params.m` (`pp`) |
| `plant_environment` | `plant/build_plant_environment.m` | `plant/environment_params.m` (`envp`) |
| `sensor_models` | `sensors/build_sensor_models.m` | `sensors/sensor_params.m` (`sp`) |
| `fsw_estimator` | `fsw/build_fsw_estimator.m` | `fsw/estimator_params.m` (`est`, ICD-005 `est.*`) |
| `fsw_rate_ctrl` | `fsw/build_fsw_rate_ctrl.m` | `fsw/rate_ctrl_params.m` (`rate`, ICD-005 `rate.*`) |
| `fsw_attitude_ctrl` | `fsw/build_fsw_attitude_ctrl.m` | `fsw/att_ctrl_params.m` (`att`, ICD-005 `att.*`) |
| `fsw_pos_ctrl` | `fsw/build_fsw_pos_ctrl.m` | `fsw/pos_ctrl_params.m` (`pos`, ICD-005 `pos.*`) |
| `fsw_allocation` | `fsw/build_fsw_allocation.m` | `fsw/alloc_params.m` (`alloc`, from a `propulsion_params` set: ICD-005 `frame.*`, `prop.*`; the mixer comes from `fsw/alloc_init.m`) |
| `fsw_mode_logic` | `fsw/build_fsw_mode_logic.m` | `fsw/mode_logic_params.m` (`ml`, ICD-005 `rc.*`, `batt.*` and the mode logic group) |

## Running the tests

Each suite has a runner that prints a detailed log and saves the results. Times are on an Apple-silicon Mac with R2026b:

| Suite | Runner | Tests | Time |
|-------|--------|-------|------|
| `plant_6dof` | `plant/run_plant_6dof_tests` | 10 | ~2 min |
| `plant_propulsion` | `plant/run_plant_propulsion_tests` | 9 | ~0.5 min |
| `plant_environment` | `plant/run_plant_environment_tests` | 9 | ~5 min (one 3600 s turbulence run is most of it) |
| `sensor_models` | `sensors/run_sensor_models_tests` | 10 | ~3 min |
| `fsw_estimator` | `fsw/run_fsw_estimator_tests` | 13 | ~8 min (closed-loop runs) |
| `fsw_rate_ctrl` | `fsw/run_fsw_rate_ctrl_tests` | 14 | ~2 min |
| `fsw_attitude_ctrl` | `fsw/run_fsw_attitude_ctrl_tests` | 13 | ~2 min |
| `fsw_pos_ctrl` | `fsw/run_fsw_pos_ctrl_tests` | 18 | ~3 min |
| `fsw_allocation` | `fsw/run_fsw_allocation_tests` | 12 | ~1.5 min |
| `fsw_mode_logic` | `fsw/run_fsw_mode_logic_tests` | 18 | ~5.5 min |

`results = runtests('test_<model>')` also works for a quick run without saving.

The `fsw_estimator` tests fly the plant + sensors + estimator in a closed-loop harness (`fsw/build_estimator_harness.m`) using a **test-only** truth-feedback stabilizer (`fsw/test_stabilizer_step.m`). Neither is flight software.

The `fsw_rate_ctrl` tests fly the 7" quad placeholders in `fsw/build_rate_ctrl_harness.m`: plant + sensors + `fsw_estimator` + `fsw_rate_ctrl` + `fsw_allocation`. Two small **test-only** blocks sit between the FSW models: one adds a torque injection between the controller and allocation (test 10 measures the loop margins that way), and one can hide allocation's saturation flags from the controller (anti-windup off, test 12). The test-only mixer that stood in for allocation until model 9 is gone. All harnesses below carry `fsw_allocation` the same way.

The `fsw_allocation` tests run the mixer for quad-X, quad-+, hex-X, octo-X and an off-centre CG through the plant's own motor equations (same code, parameters only), check the desaturation on 20,000 random demands, and fly the rate harness for airmode at hover and at zero throttle and for a 7" hex-X.

The `fsw_attitude_ctrl` tests use `fsw/build_att_ctrl_harness.m`, the same harness with `fsw_attitude_ctrl` (500 Hz) in front of `fsw_rate_ctrl` and a switch at the ICD-002 boundary. Tests 8 to 11 feed truth `VehicleState` to both controllers (M2 controller verification); test 13 flies on `fsw_estimator` to record how far the estimate drifts during a held tilt. Test 9 measures the outer-loop margins by injecting a multisine body-rate setpoint between the two controllers.

The `fsw_pos_ctrl` tests use `fsw/build_pos_ctrl_harness.m`, the attitude harness with `fsw_pos_ctrl` (50 Hz) in front of `fsw_attitude_ctrl`, `VehicleState` and `FlightMode` brought down to 50 Hz and the `AttitudeSetpoint` held up to 500 Hz. The pilot input is a `PositionSetpoint` plus armed and flags. Tests 8 to 16 fly on truth; test 18 flies a position step on `fsw_estimator` (whose altitude starts at 0, ICD-002). Test 12 measures the velocity-loop margins by injecting a multisine through the `accel_n` feed-forward, which adds straight to the acceleration setpoint.

The `fsw_mode_logic` tests use `fsw/build_mode_logic_harness.m`: the position harness with `fsw_mode_logic` (500 Hz) in charge. Its inputs are a scripted receiver (`RcInput` at a 50 Hz packet rate) and battery voltage; the vehicle starts on the ground at home. Two routing blocks do what the scheduler does (ICD-003): the attitude controller takes `fsw_pos_ctrl`'s setpoint while `FlightMode.flags` bit2 is set and mode logic's (ANGLE) otherwise, the rate controller takes the attitude controller's while bit1 is set and mode logic's (ACRO) otherwise. Tests 10 to 16 fly ANGLE, ALT_HOLD and POS_HOLD from takeoff to landing and disarm, an RC-loss RTL, the airmode gate on the ground, a battery failsafe and a bumpless re-engage, on truth; test 17 flies a whole mission (takeoff, position hold, RTL switch, landing) on `fsw_estimator`. Running another suite in the same MATLAB session after a suite with a code generation test can leave a referenced model dirty, and the next harness save fails: run each suite in a fresh session.

Vehicle parameters: the vehicle is a 7" quad. `plant_params('7in')` and `propulsion_params('quad_x_7in')` hold its placeholder numbers (ICD-005 open items); the no-argument defaults are still the 5" set models 1 to 5 were verified with.

## Outputs

| What | Where | In git? |
|------|-------|---------|
| Test results and key numbers | `<folder>/results/*_test_results.mat`, `*_test_metrics.mat` | No (`models/**/results/` is ignored) |
| Estimator back-to-back vectors | `test-vectors/estimator/` (see its README) | README only; the data (~54 MB) is regenerated by `fsw_estimator` test 13 |
| Rate controller back-to-back vectors | `test-vectors/rate_ctrl/` (see its README) | README only; the data (~4 MB) is regenerated by `fsw_rate_ctrl` test 8 |
| Attitude controller back-to-back vectors | `test-vectors/att_ctrl/` (see its README) | README only; the data (~2 MB) is regenerated by `fsw_attitude_ctrl` test 7 |
| Position controller back-to-back vectors | `test-vectors/pos_ctrl/` (see its README) | README only; the data (~1 MB) is regenerated by `fsw_pos_ctrl` test 7 |
| Allocation back-to-back vectors | `test-vectors/alloc/` (see its README) | README only; the data (~4 MB) is regenerated by `fsw_allocation` test 8 |
| Mode logic back-to-back vectors | `test-vectors/mode_logic/` (see its README) | README only; the data (~17 MB) is regenerated by `fsw_mode_logic` test 9 |
| Build caches | `slprj/`, `*.slxc`, generated code folders | No (ignored) |
| Temporary harnesses | Temporary folders made by the tests | No |
