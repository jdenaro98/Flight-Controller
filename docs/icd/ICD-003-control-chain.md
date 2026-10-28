# ICD-003 Control Chain

Status: draft v0.1
Covers the messages between mode logic and the cascaded controllers, ending at the allocation input.

```
RcInput / mission --> fsw_mode_logic --> FlightMode + PositionSetpoint
PositionSetpoint --> fsw_pos_ctrl --> AttitudeSetpoint
AttitudeSetpoint --> fsw_attitude_ctrl --> RateSetpoint
RateSetpoint --> fsw_rate_ctrl --> TorqueThrustDemand --> fsw_allocation
fsw_allocation --> AllocationStatus --> fsw_rate_ctrl (next step, anti-windup)
```

Each mode decides which level it injects at: acro writes `RateSetpoint` directly, angle writes `AttitudeSetpoint`, position hold writes `PositionSetpoint`. Lower controllers don't know which mode is active, except via `FlightMode.flags`.

## FlightMode (50 Hz, and on change)
| Field | Type | Notes |
|-------|------|-------|
| `t_us` | u64 | |
| `mode` | u8 enum | 0 DISARMED, 1 ACRO, 2 ANGLE, 3 ALT_HOLD, 4 POS_HOLD, 5 RTL, 6 LAND, 7 FAILSAFE, 8 AUTOTUNE |
| `armed` | bool | |
| `flags` | u16 bitfield | bit0 rate_ctrl_enabled, bit1 att_ctrl_enabled, bit2 vel_ctrl_enabled, bit3 pos_ctrl_enabled, bit4 integrators_frozen (on ground), bit5 airmode |
| `failsafe_reason` | u8 enum | 0 none, 1 rc_loss, 2 low_batt, 3 estimator, 4 geofence, 5 sensor |

## PositionSetpoint (50 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `pos_n` | [f32;3] | m | N | NaN in an axis = not controlled in position |
| `vel_n` | [f32;3] | m/s | N | Feed-forward, or the setpoint when pos is NaN |
| `accel_n` | [f32;3] | m/s² | N | Feed-forward |
| `yaw_rad` | f32 | rad | | NaN = hold/use `yaw_rate` |
| `yaw_rate` | f32 | rad/s | | |

## AttitudeSetpoint (500 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `q_nb_sp` | [f32;4] | | N<-B | Desired attitude |
| `yaw_rate_ff` | f32 | rad/s | N | Yaw feed-forward: rate about the N down axis (a turn about vertical). The attitude controller maps it into body as `yaw_rate_ff · R_NBᵀ·[0,0,1]` (was frame B until 2026-10-28) |
| `thrust` | f32 | normalized | | 0..1 collective, passed through to `TorqueThrustDemand` |

## RateSetpoint (1 kHz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `rate_b_sp` | [f32;3] | rad/s | B | |
| `thrust` | f32 | normalized | | 0..1 |

## TorqueThrustDemand (1 kHz) -> allocation
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | Time of validity of the rates it was computed from (`VehicleState.t_us`) |
| `torque_b` | [f32;3] | normalized | B | −1..+1 per axis, see Normalized torque below |
| `thrust` | f32 | normalized | | 0..1, passed through from the setpoint |

Design note: normalized torque demand is the main thing that makes gains portable. The physical scaling (arm length, kT, kQ, max ω) lives in allocation and the vehicle config. Autotune then only has to fix the residual difference.

### Normalized torque
Torque 1 on an axis is the moment produced when every motor's thrust moves by half of its full thrust in the direction that helps that axis:

τ_max,axis = 0.5 · T_max · Σ_i |∂M_axis/∂T_i|

where ∂M/∂T_i is motor i's moment per newton of thrust from the frame geometry (`motor_wrench`, ICD-005 `frame.*`): its lever arm for roll and pitch, `kq/kt` for yaw. Thrust is normalized the same way: 1 is every motor at full thrust. Allocation's normalized effectiveness matrix therefore has rows [mean thrust_norm; τ_axis/τ_max,axis] per unit of motor thrust_norm, and its mixer is the pseudo-inverse of that. For a quad-X this is the usual "motor = thrust ± 0.5·roll ± 0.5·pitch ± 0.5·yaw".

The plant gain the rate controller sees is K = τ_max/J per axis. 7" quad placeholders (`plant_params('7in')`, `propulsion_params('quad_x_7in')`): T_max 15.9 N, τ_max 3.49 N·m roll/pitch and 0.57 N·m yaw, K ≈ 500 rad/s² roll/pitch and 44 rad/s² yaw (494 and 44 at the 100 m test altitude).

## AllocationStatus (1 kHz) allocation -> rate controller
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | Of the demand it answers |
| `saturated` | [bool;4] | | roll, pitch, yaw, thrust: allocation could not deliver that part of the demand this step |

The rate controller reads the previous step's status (a one-step delay, which also keeps the loop free of algebraic loops in Simulink). An axis integrator is frozen while that axis is saturated and the error has the same sign as the controller's last output (it would push further into the limit); it is free to unwind. (Moved out of `TorqueThrustDemand`, where it flowed against the message direction, 2026-10-28.)

## RateCtrlStatus (1 kHz, logging and autotune)
Answers the `ControllerStatus` open item for the rate loop: `t_us`; `p`, `i`, `d`, `ff` [f32;3] (the terms, normalized torque); `frozen`, `clamped` [bool;3] (anti-windup freeze, output clamp at ±1); `active` (armed and enabled, inputs finite); `nonfinite_count` u32 (steps skipped on a non-finite input). Bus `RateCtrlStatus` in `models/fsw/rate_ctrl_buses.m`.

## AttCtrlStatus (500 Hz, logging and tuning)
`t_us`; `err_b` [f32;3] rad (the attitude error 2·vec(q_e) after the tilt-priority blend, so its yaw part is scaled by `yaw_w`); `limited` [bool;3] (rate setpoint clamped at `att.rate_limit`); `active` (armed and enabled, inputs finite); `nonfinite_count` u32. Bus `AttCtrlStatus` in `models/fsw/att_ctrl_buses.m`.

## Attitude controller (`fsw_attitude_ctrl`, `models/fsw/att_ctrl_step.m`)
500 Hz. Proportional on a tilt-priority quaternion error (Brescianini, Hehn and D'Andrea, 2013), no integrator (the rate loop's integrator takes out steady torque offsets):

1. q_red is the shortest rotation taking the body z-axis onto the setpoint's (both in N), so q_d,red = q_red ⊗ `q_nb` has the setpoint's tilt and the current heading.
2. The rest, q_mix = q_d,red⁻¹ ⊗ `q_nb_sp`, is a rotation about body z by ψ; keep only ψ·`yaw_w`, with `yaw_w` = kp_yaw/kp_roll: q_d = q_d,red ⊗ [cos(yaw_w·ψ/2), 0, 0, sin(yaw_w·ψ/2)].
3. q_e = `q_nb`⁻¹ ⊗ q_d, sign flipped so its scalar part is ≥ 0 (the shorter way round); `rate_b_sp` = clamp(k ∘ 2·vec(q_e) + `yaw_rate_ff`·R_NBᵀe3, ±`att.rate_limit`) with k = [kp_roll, kp_pitch, kp_yaw/yaw_w].

Small errors therefore see exactly `att.kp` per axis; a big yaw error no longer bends the tilt path (yaw authority is about 11x weaker than roll on the 7"). A 180° tilt error (z-axes opposite) has no unique shortest rotation and uses the full setpoint instead.

- Disarmed or `flags` bit1 clear: zero rate setpoint, thrust passed through (in ACRO, mode logic feeds the rate loop directly).
- A non-finite or near-zero quaternion, or a non-finite `yaw_rate_ff`, gives zero rate and is counted in `nonfinite_count`; quaternions are normalized on the way in. A non-finite thrust becomes 0.
- No setpoint shaping: a step in `q_nb_sp` is a step in `rate_b_sp` of up to `rate_limit`. Shaping belongs to mode logic (stick smoothing), and the motor clipping it causes to allocation (airmode); see Open items.

## Rate controller (`fsw_rate_ctrl`, `models/fsw/rate_ctrl_step.m`)
Per axis, e = `rate_b_sp` − `rate_b`:

u = kp·e + I − kd·LPF(d`rate_b`/dt) + kff·LPF(d`rate_b_sp`/dt), `torque_b` = clamp(u, −1, 1)

- D-term on the measurement (no kick on a setpoint step); feed-forward on the setpoint derivative. kff = kd gives the setpoint the response of a D-on-error controller.
- I sums ki·e·dt, clamped to ±`rate.i_limit`, frozen per the AllocationStatus rule above and on all axes while `FlightMode.flags` bit4 (integrators_frozen) is set.
- Disarmed or `flags` bit0 clear: state reset, zero torque, thrust passed through. The first step after a reset seeds the derivative history (no D or FF kick).
- A non-finite input skips the step: zero torque, state untouched, counted in `nonfinite_count`.

## Requirements (to verify in M2)
- Rate loop: bandwidth ≥ 15 Hz roll/pitch on the reference quad, phase margin ≥ 45°, gain margin ≥ 6 dB, with the modelled delay. The reference quad is now the 7" (it was written for a 5"); the 7" placeholders meet it in sim (2026-10-28, `fsw_rate_ctrl` test 10, 1.7 ms modelled delay): roll/pitch crossover 15.1 Hz, closed-loop bandwidth 24.6 Hz, phase margin 70°, gain margin 16.4 dB; yaw crossover 2.3 Hz, phase margin 54°, gain margin 27 dB. Revisit once the real frame's numbers are in.
- Attitude loop: 3-5x below rate-loop bandwidth. Met in sim (2026-10-28, `fsw_attitude_ctrl` tests 8 and 9, truth state, 7" placeholders, kp [20, 20, 3]): roll/pitch crossover 3.26 Hz (4.6x below the rate loop's 15.1 Hz), phase margin 75°, gain margin 19 dB, closed-loop bandwidth 4.6 Hz, 0.3° step rise 72 ms with no overshoot; yaw crossover 0.46 Hz, phase margin 81°, gain margin 17 dB. A 20° roll step settles in 0.17 s with 2.4% overshoot while clipping the motors 2.4% of the time.
- No integrator wind-up when allocation saturates (test: full-stick roll at full throttle). Met in sim with the test-only mixer (test 12): 0.3% overshoot, settled 0.18 s after release; 8.7% and 0.47 s with anti-windup off.

## Open items
- [x] Whether to carry a `ControllerStatus` message: yes, `RateCtrlStatus` for the rate loop (2026-10-28). The outer loops get theirs when they are built.
- [ ] Allocation needs airmode or desaturation: at the 7" hover thrust (thrust_norm ≈ 0.155) the low side has only ≈0.3 of normalized torque before motors hit idle, so a sharp 0.5 rad/s setpoint step would clip the motors on its feed-forward kick alone (≈1.0 on the first step). The rate tests use 0.1 rad/s steps for that reason.
- [ ] Estimator tilt drift during a held tilt (found by `fsw_attitude_ctrl` test 13): a multirotor's accelerometer measures thrust, not gravity, so the stage-1 gravity tilt reference pulls the estimate towards level while the vehicle holds a bank and accelerates. On the 20° roll step the estimate lagged truth by up to 5.2° and the vehicle was at 24.5° true 1 s after the step. The GPS reference (ICD-002) needs a 1 s window first. Fix in the estimator (lower `kp_acc` or gate it on expected thrust acceleration), then rerun test 13.
- [ ] Thrust in normalized units vs Newtons for the position loop (Newtons needs mass/kT; normalized is simpler, start there).
