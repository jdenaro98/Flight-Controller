# ICD-004 Actuator Bus

Status: draft v0.1
Producer: `fsw_allocation`
Consumer: `plant_propulsion` (sim) / ESC output driver (target) / HIL link (board -> PC)

## ActuatorCommand (1 kHz)
Message ID 0x30 (`fc_msgs::ActuatorCommand`, `ICD_004_MAJOR` 0). Published by the control task on every step (FW-2 WP1); disarmed until bench arming (FW-2 WP4).

| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | Time the command was computed |
| `motor` | [f32;8] | normalized | 0..1 per motor, index = ICD-005 motor index. Unused slots = 0. 8 slots covers quad, hex, octo |
| `num_motors` | u8 | | From vehicle config |
| `armed` | bool | | Driver must output the protocol's disarmed value (DShot 0 / PWM min) when false, regardless of `motor` |

In Simulink the bus is `ActuatorCommand` in `models/common/define_buses.m`, with `motor` as `single` exactly as the flight core produces it. `plant_propulsion` casts it to double at its input.

`motor[i]` is a *thrust-linearized* command: allocation computes desired per-motor thrust, then applies the inverse thrust curve (ICD-005 `thrust_expo`) so that the ESC driver maps 0..1 linearly to its protocol range. The driver knows nothing about thrust; the flight core knows nothing about DShot.

Exactly (`fsw_allocation`, `models/fsw/alloc_step.m`, 2026-10-30): the driver maps `motor` u to an ESC output u_esc = `idle` + (1 − `idle`)·u while armed (the table below), and the motor's thrust is thrust_norm = (1 − e)·u_esc + e·u_esc² of full thrust, with e = `prop.thrust_expo`. Allocation picks thrust_norm per motor within [`tn_min`, 1], where `tn_min` is the thrust at u = 0 (idle), and sends u = (x − `idle`)/(1 − `idle`) with x the root of (1 − e)·x + e·x² = thrust_norm. `plant_propulsion` implements the same driver map and curve (its own `plant_thrust_curve`), and the two agree to 1.2e-7 when e matches (`fsw_allocation` test 5).

## ActuatorFeedback (optional, 1 kHz, from bidirectional DShot / ESC telemetry)
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `rpm` | [f32;8] | rev/min | Electrical RPM already divided by pole pairs |
| `valid` | [bool;8] | | |

Used by RPM notch filtering and by autotune to identify the motor time constant directly. The plant model can produce it from ω.

## Driver mapping (target only, not part of the flight core)
| Protocol | 0.0 maps to | 1.0 maps to |
|----------|-------------|-------------|
| PWM | `pwm_min_us` (ICD-005), plus `idle` | `pwm_max_us` |
| DShot | 48 + idle offset | 2047 |

## Requirements
- Command-to-ESC latency < 100 µs after allocation completes.
- On any flight-core fault or watchdog timeout, the driver outputs disarmed values within 1 control period.

## Open items
- [ ] ESC protocol choice (DShot300/600, bidirectional or not).
- [ ] Servo outputs (for future tilt-rotor/fixed-wing) as a separate `ServoCommand` or more slots here.
