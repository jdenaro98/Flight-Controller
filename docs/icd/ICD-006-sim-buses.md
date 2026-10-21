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

## EnvState
Producer: `plant_environment`. Consumer: `plant_6dof`, `plant_propulsion` (air density, later), `sensor_models`.

| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `g_n` | double[3] | m/s² | N | Gravity vector. Constant `[0, 0, 9.80665]` to start |
| `wind_n` | double[3] | m/s | N | Mean wind plus turbulence (Dryden in M3). Zeros to start |
| `rho` | double | kg/m³ | | Air density. 1.225 to start (ISA sea level) |
| `pressure_pa` | double | Pa | | Static pressure at the vehicle's altitude (for the baro model). ISA from `pos_n(3)` and a home altitude |
| `temp_k` | double | K | | Ambient temperature. 288.15 to start |
| `mag_n` | double[3] | G | N | Earth magnetic field at home. Constant vector to start (fill from the WMM for your location) |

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
- [ ] Add `MotorState` (per-motor ω, current) from `plant_propulsion` when model 2 is built; it feeds `ActuatorFeedback` (ICD-004) and battery sag.
- [ ] Decide whether `EnvState` carries LLA home or the GPS model takes it as a parameter.
