# ICD-006 Simulation-Only Buses

Status: draft v0.1 (2026-10-21)
Producer / consumer: plant and sensor models only (`plant_6dof`, `plant_propulsion`, `plant_environment`, `sensor_models`, `harness_closed_loop`)

These buses never cross into the flight core and have no Rust counterpart. They exist on the simulation side of the FSW/Simulation boundary, and in HIL they stay on the PC. They are documented here so they live in `fc_interfaces.sldd` like every other bus, with the same naming and unit rules (ICD-000), but **no FSW model may consume them**. If an FSW model needs something listed here, it belongs in ICD-001 instead.

Data type is `double` throughout (plant precision, ICD-000). Time is `t_s` in seconds (double), simulation time.

## BodyWrench
Producer: `plant_propulsion` (later summed with any other body-fixed force sources). Consumer: `plant_6dof`.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `force_b` | double[3] | N | B | Total propulsion force at the CG. Hover thrust is roughly `[0, 0, -m*g]` (thrust points up, -z body) |
| `moment_b` | double[3] | N·m | B | Total moment about the CG, including motor reaction torque (`+dir_i · kQ · ω_i²` on z, ICD-000) and thrust lever arms |

Aero drag and ground contact are **not** in this bus; `plant_6dof` computes those itself because they depend on its own states.

Both propulsion and drag scale with air density from `EnvState.rho`: thrust and prop torque are `(rho/1.225)·kt·ω²` and `(rho/1.225)·kq·ω²` (`pp.sim.rho_scaling`, on by default), and drag is `(rho/1.225)·drag_coeff·v|v|`. `kt`, `kq` and `drag_coeff` are sea-level values (ICD-005).

## EnvState
Producer: `plant_environment` (input: `KinematicState` from `plant_6dof`). Consumer: `plant_6dof` (gravity, wind, air density for drag), `plant_propulsion` (air density for thrust and torque), `sensor_models`.

Home is a parameter of `plant_environment` (`envp.home`, `models/plant/environment_params.m`), not a bus field: Seattle, `lat_rad`/`lon_rad` (WGS-84, rad, ICD-000) and two altitudes. `alt_m` is above the WGS-84 ellipsoid, as in ICD-000 LLA and ICD-002 `HomePosition`. `alt_msl_m` (50 m) is above mean sea level, which ISA needs. They are linked by the EGM96 geoid height at home: `alt_m = alt_msl_m + geoid_n_m`, with `geoid_n_m` = −22.41 m in Seattle. `pos_n` is relative to home and the ground plane is at home altitude, so altitude MSL is `h = envp.home.alt_msl_m − pos_n(3)`.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `g_n` | double[3] | m/s² | N | Gravity vector. Constant `[0, 0, 9.80665]` |
| `wind_n` | double[3] | m/s | N | Constant mean wind (`envp.wind.mean_n`, zero by default) plus optional Dryden turbulence (MIL-F-8785C low-altitude, off by default). Turbulence is generated in body axes and rotated to N with `q_nb`; its filters use airspeed `max(|vel_n − mean wind|, 1 m/s)` and height above home clamped to 10–1000 ft |
| `rho` | double | kg/m³ | | Air density `P/(R·T)` with the actual temperature, so it falls with altitude and on hot days |
| `pressure_pa` | double | Pa | | Static pressure, standard ISA troposphere profile at `h` (for the baro model). Not changed by `delta_isa_k` |
| `temp_k` | double | K | | Ambient temperature, ISA troposphere at `h` plus `envp.delta_isa_k` |

Atmosphere: ISA troposphere with a temperature offset (`envp.delta_isa_k`, K, default 0), the usual ISA+dT convention: `T_isa = 288.15 − 0.0065·h`, `P = 101325·(T_isa/288.15)^5.2559`, `T = T_isa + dT`, `rho = P/(287.05·T)`. +20 K at sea level gives `rho` = 1.1455 instead of 1.2250. The math is in `models/lib/atmosphere/isa_troposphere.m`, shared by the model and its tests.
| `mag_n` | double[3] | G | N | Earth magnetic field at home. Constant vector from WMM2025 at the home location and date, hard-coded in `environment_params.m` (recompute when home changes, and yearly) |

## KinematicState
Producer: `plant_6dof` (`kin_state` port). Consumer: `plant_environment`.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `pos_n` | double[3] | m | N | Relative to home |
| `vel_n` | double[3] | m/s | N | |
| `q_nb` | double[4] | | N<-B | Unit quaternion, scalar first |
| `omega_b` | double[3] | rad/s | B | Body rates |

Every field comes straight from `plant_6dof`'s integrators through a Bus Creator, with no algebra in between, so the port has no direct feedthrough from `wrench` or `env`. That is why it exists: `PlantTruth` does feed through from `env` (`specific_force_b` uses `g_n`, and drag uses `wind_n`), so a `plant_environment` that read `PlantTruth` would close an algebraic loop through `env`. With `KinematicState` the plant → environment → plant loop is broken by the integrators themselves, with no added delay.

Wiring rule: put the plant models into a looped harness as subsystems holding a copy of each model's contents (`Simulink.BlockDiagram.copyContentsToSubsystem`), not as Model blocks. Simulink treats a Model block as feeding every input through to every output as soon as any input feeds through to any output, and `plant_6dof` (`wrench`/`env` → `plant_truth`) and `plant_environment` (`kin_state` → `env`) both do. As Model blocks the loop is reported even through `kin_state`, and "Minimize artificial algebraic loop occurrences" does not help because it needs a model with no feedthrough at all. Inside one flattened diagram, feedthrough is checked block by block and the loop disappears. The test harness sets the algebraic-loop diagnostic to error to prove it.

## MotorState
Producer: `plant_propulsion`. Consumer: test harnesses, logger; later the `ActuatorFeedback` (ICD-004) RPM model and battery sag.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `omega` | double[8] | rad/s | | Motor speed per slot (ICD-005 index order), ≥ 0. Zero in slots at or past `num_motors` |
| `thrust` | double[8] | N | | Thrust per slot, along `frame.motor_axis_b` |
| `batt_v` | double | V | | Pack voltage. Constant `batt.cells · 4.0 V` until battery sag is modeled |

Motor current is not modeled yet; it comes with battery sag.

## PlantTruth
Producer: `plant_6dof`. Consumer: `sensor_models`, test harnesses, logger.

Truth signals the sensor models need that are not in `VehicleState` (ICD-002). `plant_6dof` also outputs a truth `VehicleState` (double) for the truth/estimated variant switch in the harness, cast to single at that switch.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_s` | double | s | | Simulation time |
| `specific_force_b` | double[3] | m/s² | B | What an ideal accelerometer at the CG reads: `R_BN · (accel_n − g_n)`. Reads `[0, 0, −9.81]` at rest level, zero in free fall |
| `rate_b` | double[3] | rad/s | B | True body rates (what an ideal gyro reads) |
| `ang_accel_b` | double[3] | rad/s² | B | Needed for lever-arm correction if the IMU is not at the CG |
| `q_nb` | double[4] | | N<-B | Unit quaternion, scalar first (for mag model and truth comparison) |
| `pos_n` | double[3] | m | N | Relative to home (for baro/GPS models) |
| `vel_n` | double[3] | m/s | N | For GPS model |
| `on_ground` | bool | | | Ground contact active |

## Open items
- [x] Add `MotorState` from `plant_propulsion` (done: ω, thrust, `batt_v`). Per-motor current is deferred to battery sag; `ActuatorFeedback` (ICD-004) RPM is derived from `omega` when a model needs it.
- [x] Home LLA is a `plant_environment` parameter (`envp.home`), not an `EnvState` field. The GPS model reads the same parameter set.
