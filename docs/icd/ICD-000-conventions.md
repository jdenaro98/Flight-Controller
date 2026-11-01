# ICD-000 Conventions

Status: draft v0.1. Applies to every other ICD, every Simulink bus, and every Rust message type.

## Units
SI everywhere: m, m/s, m/s², rad, rad/s, s, N, N·m, kg, V, A, Pa, K (temperature in °C is allowed only in diagnostics), magnetic field in gauss (G). No degrees inside the flight core; degrees only in ground tools and parameters explicitly suffixed `_deg`.

## Frames
| Frame | Symbol | Definition |
|-------|--------|------------|
| Local navigation | `N` | NED: x North, y East, z Down. Origin at the arming/home position. |
| Body | `B` | FRD: x Forward, y Right, z Down. Origin at the vehicle CG. |
| Sensor | `S_<name>` | The sensor's own axes as printed in its datasheet. Only drivers and sensor models use it. |
| Board | `Brd` | The flight controller PCB axes. Board -> Body rotation is a parameter (ICD-005). |
| Geodetic | `LLA` | WGS-84 latitude, longitude (rad), altitude above ellipsoid (m). |

Rule: **everything that crosses into the flight core is already in `B` or `N`.** Drivers/sensor models apply `R_B_S = R_B_Brd · R_Brd_S`.

## Attitude representation
- Quaternion, Hamilton convention, **scalar first** `[w, x, y, z]`, unit norm.
- `q_NB` rotates a vector from Body to NED: `v_N = q_NB ⊗ v_B ⊗ q_NB*`.
- Euler angles (roll φ, pitch θ, yaw ψ; ZYX intrinsic) are for display and logging only.
- Rotation matrices named `R_<to><from>`, e.g. `R_NB`.

## Sign conventions
- Positive roll = right wing down; positive pitch = nose up; positive yaw = nose right (clockwise viewed from above).
- Body rates `p, q, r` about x, y, z of `B`.
- Motor spin direction `dir_i`: `+1` = counter-clockwise viewed from above, `-1` = clockwise. A CCW prop's reaction torque turns the body clockwise viewed from above, which is positive yaw about body z (down). So `yaw_torque_i = +dir_i · kQ · ω_i²`. **Confirm this sign with the plant's single-motor test in M1.**

## Data types
- Flight core: `f32` (Simulink `single`). Plant and sensor models: `double`.
- Time: `u64` microseconds since boot (`t_us`). Simulink: `uint64` or `double` seconds in the plant, converted at the boundary.
- Booleans: `bool`. Enums: `u8` with values listed in the ICD.
- Vectors are fixed-size arrays `[f32; 3]` ordered x, y, z.

## Timestamps and validity
Every message carries `t_us` = the time the data was **sampled** (not the time it was published). Every sensor sub-message carries a `valid` flag; consumers must check it. Delay = publish time − `t_us` (transport delay); budgets are listed per ICD. Filter and decimation group delay is a separate design quantity (ICD-001 lists the IMU's).

## Rate plan (baseline, adjust after M2/M4)
| Signal / task | Rate |
|---------------|------|
| Gyro/accel hardware ODR | 8 kHz |
| IMU message to flight core (after filtering/decimation) | 1 kHz |
| Rate controller + allocation | 1 kHz |
| Attitude controller | 500 Hz |
| Estimator attitude update | 1 kHz (predict), corrections at sensor rate |
| Position/velocity controller | 50 Hz |
| Mode logic | 500 Hz (with the attitude controller, so RC stick smoothing runs above the 50-150 Hz packet rate; was 50 Hz until 2026-10-30) |
| Mag | 50-100 Hz |
| Baro | 25-50 Hz |
| GPS | 5-10 Hz |
| Telemetry out | 10-50 Hz |

## Naming
- Bus / message names: `PascalCase` (e.g. `ImuSample`). Fields: `snake_case` with frame suffix when ambiguous (`vel_n`, `rate_b`).
- Simulink bus objects use the same names as the Rust structs. One name, one meaning, everywhere.

## Versioning
Each ICD has a version. A field change that breaks layout bumps the major version; adding an optional field bumps minor. HIL packets carry the ICD major version in their header.
