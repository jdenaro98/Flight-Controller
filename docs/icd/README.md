# Interface Control Documents

These define every message that crosses a module boundary. The Simulink buses in `fc_interfaces.sldd` and the Rust types in `fsw/crates/fc-msgs` must match them field for field, with the same names.

| ICD | Scope |
|-----|-------|
| [ICD-000](ICD-000-conventions.md) | Conventions: units, frames, attitude, signs, data types, rates, naming, versioning |
| [ICD-001](ICD-001-sensor-bus.md) | Sensor bus: IMU, mag, baro, GPS, RC input (the hardware-abstraction boundary) |
| [ICD-002](ICD-002-vehicle-state.md) | Vehicle state: estimator (or truth) output |
| [ICD-003](ICD-003-control-chain.md) | Control chain: setpoints and demands between controllers |
| [ICD-004](ICD-004-actuator-bus.md) | Actuator bus: allocation output to ESC driver |
| [ICD-005](ICD-005-vehicle-config.md) | Vehicle and board configuration parameters |
| [ICD-006](ICD-006-sim-buses.md) | Simulation-only buses (plant and sensor models; never consumed by FSW) |
| [ICD-007](ICD-007-engineering-link.md) | Engineering link: board-to-PC frame format (COBS, postcard, CRC-16) and `LinkStatus` |

Change an ICD here first, in the same PR as the matching `fc-msgs` and data dictionary changes.
