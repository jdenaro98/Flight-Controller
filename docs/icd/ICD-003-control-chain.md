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
| `yaw_rate` | f32 | rad/s | | Heading rate about N down: feed-forward, and integrated into the held heading while `yaw_rad` is NaN |

NaN means "not given" in every field, Inf is always an error. Per axis, a NaN `pos_n` makes `vel_n` the velocity setpoint; with both NaN on an axis the setpoint is rejected (see the position controller below). Bus `PositionSetpoint` in `models/common/define_buses.m`.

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

## PosCtrlStatus (50 Hz, logging and tuning)
`t_us`; `vel_sp`, `acc_sp` [f32;3] (velocity setpoint after its limits, m/s; acceleration setpoint after the tilt/thrust limits, m/s², N frame); `integ` [f32;3] (velocity integrator, m/s²); `pos_ctrl` [bool;3] (axis under position control); `vel_limited`, `acc_limited` [bool;3] (speed clamp, acceleration/tilt/thrust limit); `frozen` [bool;3] (integrator held); `degraded` [bool;3] (an axis lost position or velocity control because `VehicleState` says it isn't valid); `tilt_rad` f32 (commanded thrust-axis tilt); `active`; `nonfinite_count` u32. Bus `PosCtrlStatus` in `models/fsw/pos_ctrl_buses.m`.

## Position controller (`fsw_pos_ctrl`, `models/fsw/pos_ctrl_step.m`)
50 Hz, N frame, per axis. Position P, velocity PID, then the acceleration setpoint becomes a thrust axis and a collective:

1. Axis in position control (`pos_n` finite, `flags` bit3 set, and `pos_valid` for N/E, `alt_valid` for D): v_sp = `pos.kp`·(`pos_n` − p) + `vel_n` (NaN = 0). Otherwise v_sp = `vel_n` (NaN = 0).
2. Clamp v_sp: horizontal by its norm to `pos.vel_max_xy` (so a diagonal isn't faster), vertical to −`vel_max_up`..`vel_max_down`.
3. a_sp = `vel_kp`·(v_sp − v) + I + `accel_n` (NaN = 0) − `vel_kd`·LPF(`VehicleState.accel_n`). D is on the measured acceleration (no kick on a setpoint step); its default gain is 0.
4. Specific force f = a_sp − [0, 0, g]. Limits, vertical first: horizontal |a_sp| ≤ `acc_max_xy`; −f_d within g·`thrust_min`/`hover_thrust` .. g·`thrust_max`/`hover_thrust`; then the horizontal part shrinks until the tilt is ≤ `tilt_max` and |f| fits under the thrust maximum.
5. Thrust axis z_B = −f/|f|. Heading: x_B = y_c × z_B with y_c = [−sin ψ, cos ψ, 0], so the setpoint's ZYX yaw (the heading `VehicleState` reports) is exactly ψ. ψ = `yaw_rad`, or, while that is NaN, the heading latched on the first NaN step and integrated with `yaw_rate`. `yaw_rate_ff` = `yaw_rate` (frame N down, as `AttitudeSetpoint` wants).
6. `thrust` = `hover_thrust`·|f|/g, clamped to `thrust_min`..`thrust_max`. With `pos.thrust_proj` = 1 it is also scaled by the cosine between the commanded and the current thrust axis (off by default: the attitude loop is 4x faster, and the 2 m step loses only 7 cm of height without it).

Integrator: I sums `vel_ki`·e·dt, clamped to ±`vel_i_limit`. An axis freezes while step 4 cut it and the velocity error has the same sign as the cut (it would push further in), so it is free to unwind; all axes freeze while `flags` bit4 is set; a horizontal axis also freezes without `vel_valid`.

- Disarmed or `flags` bit2 clear: state reset, level at the current heading, zero collective. In modes below position hold, mode logic feeds the attitude loop directly.
- `flags` bit3 clear (bit2 set): velocity control only on every axis.
- First enabled step: integrators at zero, which is `hover_thrust` (there is no collective input to be bumpless against), D filter seeded with the measured acceleration, heading hold not latched yet.
- Validity: no `pos_valid` → N/E fall back to velocity control; no `vel_valid` → N/E get the acceleration feed-forward only (level, integrators frozen); no `alt_valid` → D falls back to velocity control (baro + accel vertical velocity is still used). Each sets `degraded`; what to do about it (land, hold altitude) is mode logic's call.
- An axis with `pos_n` and `vel_n` both NaN, any Inf in the setpoint, or a non-finite `VehicleState` (`q_nb`, `pos_n`, `vel_n`, `accel_n`, or a near-zero `q_nb`) skips the step: level at the held heading (the current one if none), `hover_thrust`, state untouched, counted in `nonfinite_count`.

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
- Velocity loop: 3-5x below the attitude loop. Met in sim (2026-10-29, `fsw_pos_ctrl` test 12, truth state, 7" placeholders, `vel_kp` 5, `vel_ki` [1.5, 1.5, 2]): horizontal crossover 0.78 Hz (4.2x below the attitude loop's 3.26 Hz), phase margin 70°, gain margin 17.7 dB, closed-loop bandwidth 1.13 Hz; vertical crossover 0.79 Hz, phase margin 70°, gain margin 22.8 dB.
- Position loop (`pos.kp` 1, about 0.16 Hz, 5x below the velocity loop), tests 9 to 11: a 2 m horizontal step rises (10-90%) in 1.9 s, settles to 5% in 3.0 s with no overshoot and loses 7 cm of height; a 1 m climb settles in 2.5 s with no overshoot; an 8.5 m diagonal holds the speed limit on the norm (4.7 m/s, limit 5) and stays within 6 mm of the straight line; a 2 m/s velocity step settles in 0.69 s with no overshoot.
- Disturbances, tests 13 and 15: with `hover_thrust` 20% high (low) the height error peaks at 0.18 m (0.33 m) and is under 5 cm after 5.6 s (6.9 s). 5 m/s of mean wind plus light Dryden turbulence, from rest: 0.32 m worst position error, 0.11 m worst and 0.04 m RMS after the first 8 s (the integrator holds 2.6 m/s² of drag).
- No velocity-integrator wind-up when the acceleration limits cut in (test 14, a 15 m step): no overshoot and the speed stays under the 5 m/s limit; with anti-windup off, 0.14 m of overshoot and 5.26 m/s.
- No integrator wind-up when allocation saturates (test: full-stick roll at full throttle). Met in sim with the test-only mixer (test 12): 0.3% overshoot, settled 0.18 s after release; 8.7% and 0.47 s with anti-windup off.

## Open items
- [x] Whether to carry a `ControllerStatus` message: yes, `RateCtrlStatus` for the rate loop (2026-10-28). The outer loops get theirs when they are built.
- [ ] Allocation needs airmode or desaturation: at the 7" hover thrust (thrust_norm ≈ 0.155) the low side has only ≈0.3 of normalized torque before motors hit idle, so a sharp 0.5 rad/s setpoint step would clip the motors on its feed-forward kick alone (≈1.0 on the first step). The rate tests use 0.1 rad/s steps for that reason.
- [x] Estimator tilt drift during a held tilt (found by `fsw_attitude_ctrl` test 13): the stage-1 gravity tilt reference pulled the estimate towards level while the vehicle held a bank and accelerated (5.2° estimate error, 24.5° true on a 20° step). Fixed 2026-10-28 with the estimator's tilt-error gate (ICD-002, `est.acc_err_*`): 0.08° estimate error, 20.1° true, 0.17 s settling. Cost: recovery from a forced 30° tilt + 90° heading error is about 0.5 s slower (`fsw_estimator` test 3: heading 4.9° after 5 s, was 3.2°).
- [x] Thrust in normalized units vs Newtons for the position loop: normalized (2026-10-29). `fsw_pos_ctrl` maps specific force to collective with one parameter, `pos.hover_thrust` (0.154 on the 7" placeholders, 1.0 kg·g / (4 · 15.9 N)), and the vertical integrator takes out its error (±20% tested). Newtons would need mass, kT and the thrust curve in the controller, and autotune or a hover-thrust estimator can trim `hover_thrust` later.
- [ ] Hover-thrust estimate: a 20% `hover_thrust` error costs up to 0.33 m of height on enable and about 7 s to settle within 5 cm. A slow hover-thrust estimator (as PX4 has), fed by mode logic, would remove most of it.
