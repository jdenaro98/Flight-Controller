# ICD-004 Actuator Bus

Status: draft v0.1
Producer: `fsw_allocation`
Consumer: `plant_propulsion` (sim) / ESC output driver (target) / HIL link (board -> PC)

## ActuatorCommand (1 kHz)
Message ID 0x30 (`fc_msgs::ActuatorCommand`, `ICD_004_MAJOR` 0). Published by the control task on every step (FW-2 WP1); in FW-2 its contents come from the bench arming gate (WP4, `fc_core::bench`): disarmed, RC throttle passthrough (≤ 0.20 on every motor) or a single-motor test (≤ 0.15), until the flight core arrives in M5.

| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | `t_us` of the `ImuSample` the step ran on (since FW-3 WP6; the step's own timing is in `LoopStatus`). In HIL (M6) that is sim time, and it is how the PC pairs each command with the step it answers (ICD-007 "HIL") |
| `motor` | [f32;8] | normalized | 0..1 per motor, index = ICD-005 motor index. Unused slots = 0. 8 slots covers quad, hex, octo |
| `num_motors` | u8 | | From vehicle config |
| `armed` | bool | | Driver must output the protocol's disarmed value (DShot 0 / PWM min) when false, regardless of `motor` |

In Simulink the bus is `ActuatorCommand` in `models/common/define_buses.m`, with `motor` as `single` exactly as the flight core produces it. `plant_propulsion` casts it to double at its input.

`motor[i]` is a *thrust-linearized* command: allocation computes desired per-motor thrust, then applies the inverse thrust curve (ICD-005 `thrust_expo`) so that the ESC driver maps 0..1 linearly to its protocol range. The driver knows nothing about thrust; the flight core knows nothing about DShot.

Exactly (`fsw_allocation`, `models/fsw/alloc_step.m`, 2026-10-30): the driver maps `motor` u to an ESC output u_esc = `idle` + (1 − `idle`)·u while armed (the table below), and the motor's thrust is thrust_norm = (1 − e)·u_esc + e·u_esc² of full thrust, with e = `prop.thrust_expo`. Allocation picks thrust_norm per motor within [`tn_min`, 1], where `tn_min` is the thrust at u = 0 (idle), and sends u = (x − `idle`)/(1 − `idle`) with x the root of (1 − e)·x + e·x² = thrust_norm. `plant_propulsion` implements the same driver map and curve (its own `plant_thrust_curve`), and the two agree to 1.2e-7 when e matches (`fsw_allocation` test 5).

## ActuatorFeedback (optional, 1 kHz, from bidirectional DShot / ESC telemetry)
Message ID 0x31 (`fc_msgs::ActuatorFeedback`, `ICD_004_MAJOR` 0). Defined in FW-2 WP2; nothing publishes it until bidirectional DShot (WP2 stretch, or M7/M9).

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

DShot exactly (`fc_drivers::dshot::throttle`): value = round(48 + u_esc·1999) with u_esc = `idle` + (1 − `idle`)·u, so with `prop.idle` = 0.05, u = 0 sends 148 and u = 1 sends 2047. `armed` false sends 0 (motor stop). u is clamped to 0..1 and NaN counts as 0. `esc.motor_map` picks the physical output for each motor; outputs beyond `num_motors` send 0.

Target (FW-2 WP2, `fsw/crates/fc-firmware/src/motors.rs`): DShot600 on TIM1 CH1-CH4, one TIM1_UP DMA burst per bit for all four outputs, sent from the IMU executor right after each control step. The driver also sends 0 when no new command arrives within 1.5 ms (one control period plus margin).

## Requirements
- Command-to-ESC latency < 100 µs after allocation completes.
- On any flight-core fault or watchdog timeout, the driver outputs disarmed values within 1 control period.

## Open items
- [x] ESC protocol choice: DShot600 to AM32 (FW-2 WP2). Bidirectional DShot is a later stretch.
- [ ] Servo outputs (for future tilt-rotor/fixed-wing) as a separate `ServoCommand` or more slots here.
