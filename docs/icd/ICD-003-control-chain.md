# ICD-003 Control Chain

Status: draft v0.1
Covers the messages between mode logic and the cascaded controllers, ending at the allocation input.

```
RcInput / mission --> fsw_mode_logic --> FlightMode + PositionSetpoint
PositionSetpoint --> fsw_pos_ctrl --> AttitudeSetpoint
AttitudeSetpoint --> fsw_attitude_ctrl --> RateSetpoint
RateSetpoint --> fsw_rate_ctrl --> TorqueThrustDemand --> fsw_autotune --> fsw_allocation
fsw_allocation --> AllocationStatus --> fsw_rate_ctrl (next step, anti-windup)
```

Each mode decides which level it injects at: acro writes `RateSetpoint` directly, angle writes `AttitudeSetpoint`, position hold writes `PositionSetpoint`. Lower controllers don't know which mode is active, except via `FlightMode.flags`. The scheduler routes by the flags: the attitude controller takes `fsw_pos_ctrl`'s `AttitudeSetpoint` while bit2 is set and mode logic's otherwise, the rate controller takes the attitude controller's `RateSetpoint` while bit1 is set and mode logic's otherwise (`models/fsw/build_mode_logic_harness.m`, blocks `route_att_sp` and `route_rate_sp`).

## Rust types (FW-3)
`fc_msgs::control`: `FlightMode` 0x22, `PositionSetpoint` 0x23, `AttitudeSetpoint` 0x24, `RateSetpoint` 0x25, `TorqueThrustDemand` 0x26, `AllocationStatus` 0x27, `RateCtrlStatus` 0x28, `AllocLog` 0x29, `AttCtrlStatus` 0x2A, `PosCtrlStatus` 0x2B, `ModeLogicStatus` 0x2C (link/log IDs). Ports: `fc_core::modes`, `fc_core::control::{position, attitude, rate}`, `fc_core::allocation`, wired in `fc_core::control_loop`.

**Rust scheduling** (`fc_core::control_loop`, FW-3). One step per `ImuSample` (~978 Hz on the ICM-42688's clock): estimator, mode logic (every 2nd step), position (every 20th, on a mode-logic step), attitude (every 2nd), rate, the autotune slot, allocation. Each stage gets the measured time since it last ran as its `dt` (its nominal `dt` when the sample times aren't believable); the vector replays pass the nominal `dt`. The handoffs copy the harness's rate transitions: fast to slow is the same step, slow to fast is held one fast step, so rate and allocation see the previous step's `FlightMode` and setpoints and attitude sees the position controller's previous output (the controllers were tuned with these delays). The autotune slot passes the demand through until the autotune port (M9), so AUTOTUNE flies its ALT_HOLD setpoints with no excitation. On the target the FW-2 bench gate (`docs/bench-arming.md`) sits after allocation: a motor turns only while both the gate and mode logic are armed.

**Verified (M5).** Each port against its model's vectors (rate, attitude, position, allocation and its `init` on quad-X and hex-X, mode logic): integers, booleans, modes, flags, check bits and failsafe reasons exact, floats to single precision. Whole chain: `closed_loop/quad_est` and `hex_est` (72 s) replayed through `ControlLoop` with `FlightMode` identical on every step and motors within 0.005 / 0.007. SIL (`harness_closed_loop` `fsw_host` 2, test t11): modes identical while armed, paths within 5 mm of MIL. Target (`docs/timing-fw3.md`): worst step 54 µs, INT1 → DShot 137 µs, 0 overruns in 10 min. The flight-path code is panic-free (clippy warns on `unwrap`, `expect`, `panic` and unproven indexing in `fc-core`, and it is clean).

## FlightMode (500 Hz, from `fsw_mode_logic`)
| Field | Type | Notes |
|-------|------|-------|
| `t_us` | u64 | |
| `mode` | u8 enum | 0 DISARMED, 1 ACRO, 2 ANGLE, 3 ALT_HOLD, 4 POS_HOLD, 5 RTL, 6 LAND, 7 FAILSAFE, 8 AUTOTUNE |
| `armed` | bool | |
| `flags` | u16 bitfield | bit0 rate_ctrl_enabled, bit1 att_ctrl_enabled, bit2 vel_ctrl_enabled, bit3 pos_ctrl_enabled, bit4 integrators_frozen (on ground), bit5 airmode |
| `failsafe_reason` | u8 enum | 0 none, 1 rc_loss, 2 low_batt, 3 estimator, 4 geofence, 5 sensor |

As `fsw_mode_logic` sets them: `mode` is the mode actually flying (the requested one after degradation or a failsafe; the request is in `ModeLogicStatus`). AUTOTUNE flies as ALT_HOLD, or ANGLE without an altitude estimate, and reports 8 unless a failsafe has taken over. Flags: ACRO 1, ANGLE 3, ALT_HOLD/POS_HOLD/RTL/LAND/FAILSAFE/AUTOTUNE 15 (AUTOTUNE as ANGLE 3), disarmed 0; plus bit4 while armed and landed, bit5 while armed and airborne (`ml.airmode` = 1). Never both. `failsafe_reason` 3 means the requested mode was degraded for lack of a valid estimate; reason 5 is not used yet.

## RateGains and AutotuneStatus (1 kHz, from `fsw_autotune`)
`RateGains`: `t_us`; `kp`, `ki`, `kd`, `kff` [f32;3] (ICD-005 `rate.*`); `valid` (a tune finished; goes false when the next run starts or a run aborts). Nothing in the flight core reads it in flight: the parameter store commits it at disarm. Bus in `models/fsw/autotune_buses.m`.

`AutotuneStatus`: `t_us`; `state` u8 (0 idle, 1 waiting for quiet flight, 2 running, 3 done, 4 aborted); `axis` u8 (1 roll, 2 pitch, 3 yaw, 0 not running); `freq_index` u8; `injecting`; `abort_reason` u8 (0 none, 1 left the mode or disarmed, 2 stick, 3 attitude or rate limit, 4 non-finite input, 5 retries used up, 6 fit or gains refused); `retries` u8 (this axis); `spread` f32 (the last point's half-window disagreement); `K` [f32;3] rad/s² per unit torque; `tau`, `td` [f32;3] s; `fit_err`, `fc_pred` (Hz), `pm_pred` (rad), `gm_pred` (dB) [f32;3]; `nonfinite_count` u32.

## PositionSetpoint (50 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `pos_n` | [f32;3] | m | N | NaN in an axis = not controlled in position |
| `vel_n` | [f32;3] | m/s | N | Feed-forward, or the setpoint when pos is NaN |
| `accel_n` | [f32;3] | m/s² | N | Feed-forward |
| `yaw_rad` | f32 | rad | | NaN = hold/use `yaw_rate` |
| `yaw_rate` | f32 | rad/s | | Heading rate about N down: feed-forward, and integrated into the held heading while `yaw_rad` is NaN |
| `hover_thrust` | f32 | normalized | | Collective that hovers: mode logic's estimate. NaN, or outside `pos.thrust_min`..`thrust_max`, = use the `pos.hover_thrust` parameter (added 2026-10-30) |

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

where ∂M/∂T_i is motor i's moment per newton of thrust from the frame geometry (`motor_wrench`, ICD-005 `frame.*`): its lever arm for roll and pitch, `kq/kt` for yaw. Thrust is normalized the same way: 1 is every motor at full thrust. Allocation's normalized effectiveness matrix therefore has rows [mean thrust_norm; τ_axis/τ_max,axis] per unit of motor thrust_norm, and its mixer is the pseudo-inverse of that (`models/fsw/alloc_init.m`, see Allocation below). For a quad-X this is the usual "motor = thrust ± 0.5·roll ± 0.5·pitch ± 0.5·yaw".

Torque 1 is a scale, not a guaranteed capability: on a quad-X it needs the motors to span 1.0 of thrust_norm, and only 1 − `tn_min` (0.9975 at 5% idle) is there. On a hex-X the pseudo-inverse needs 1.33. The rate controller's ±1 output clamp is therefore never the binding limit. Allocation is, and it reports it in `AllocationStatus`.

The plant gain the rate controller sees is K = τ_max/J per axis. 7" quad placeholders (`plant_params('7in')`, `propulsion_params('quad_x_7in')`): T_max 15.9 N, τ_max 3.49 N·m roll/pitch and 0.57 N·m yaw, K ≈ 500 rad/s² roll/pitch and 44 rad/s² yaw (494 and 44 at the 100 m test altitude).

## AllocationStatus (1 kHz) allocation -> rate controller
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | Of the demand it answers |
| `saturated` | [bool;4] | | roll, pitch, yaw, thrust: allocation could not deliver that part of the demand this step |

Per axis (2026-10-30, `fsw_allocation`): roll and pitch are flagged together when allocation had to scale them down (each only if its demand is non-zero), yaw when it was scaled down, thrust when the collective was clamped or shifted to make room. All four are set on a step skipped for a non-finite demand. (The test-only mixer that stood in until model 9 set all four on any motor clip.)

The rate controller reads the previous step's status (a one-step delay, which also keeps the loop free of algebraic loops in Simulink). An axis integrator is frozen while that axis is saturated and the error has the same sign as the controller's last output (it would push further into the limit); it is free to unwind. (Moved out of `TorqueThrustDemand`, where it flowed against the message direction, 2026-10-28.)

## RateCtrlStatus (1 kHz, logging and autotune)
Answers the `ControllerStatus` open item for the rate loop: `t_us`; `p`, `i`, `d`, `ff` [f32;3] (the terms, normalized torque); `frozen`, `clamped` [bool;3] (anti-windup freeze, output clamp at ±1); `active` (armed and enabled, inputs finite); `nonfinite_count` u32 (steps skipped on a non-finite input). Bus `RateCtrlStatus` in `models/fsw/rate_ctrl_buses.m`.

## AttCtrlStatus (500 Hz, logging and tuning)
`t_us`; `err_b` [f32;3] rad (the attitude error 2·vec(q_e) after the tilt-priority blend, so its yaw part is scaled by `yaw_w`); `limited` [bool;3] (rate setpoint clamped at `att.rate_limit`); `active` (armed and enabled, inputs finite); `nonfinite_count` u32. Bus `AttCtrlStatus` in `models/fsw/att_ctrl_buses.m`.

## PosCtrlStatus (50 Hz, logging and tuning)
`t_us`; `vel_sp`, `acc_sp` [f32;3] (velocity setpoint after its limits, m/s; acceleration setpoint after the tilt/thrust limits, m/s², N frame); `integ` [f32;3] (velocity integrator, m/s²); `pos_ctrl` [bool;3] (axis under position control); `vel_limited`, `acc_limited` [bool;3] (speed clamp, acceleration/tilt/thrust limit); `frozen` [bool;3] (integrator held); `degraded` [bool;3] (an axis lost position or velocity control because `VehicleState` says it isn't valid); `tilt_rad` f32 (commanded thrust-axis tilt); `active`; `nonfinite_count` u32. Bus `PosCtrlStatus` in `models/fsw/pos_ctrl_buses.m`.

## AllocLog (1 kHz, logging and tuning)
`t_us`; `thrust_norm` [f32;8] (per-motor thrust after desaturation, 0..1 of full thrust); `achieved` [f32;4] (thrust, roll, pitch, yaw actually delivered, normalized: `B`·`thrust_norm`); `rp_scale`, `yaw_scale` f32 (the factors applied to the roll/pitch and yaw demand, 1 = delivered in full); `thrust_shift` f32 (collective added (+) or removed (−) to make room); `airmode`, `active` (armed and the demand finite); `nonfinite_count` u32. Bus `AllocLog` in `models/fsw/alloc_buses.m`.

## Position controller (`fsw_pos_ctrl`, `models/fsw/pos_ctrl_step.m`)
50 Hz, N frame, per axis. Position P, velocity PID, then the acceleration setpoint becomes a thrust axis and a collective:

1. Axis in position control (`pos_n` finite, `flags` bit3 set, and `pos_valid` for N/E, `alt_valid` for D): v_sp = `pos.kp`·(`pos_n` − p) + `vel_n` (NaN = 0). Otherwise v_sp = `vel_n` (NaN = 0).
2. Clamp v_sp: horizontal by its norm to `pos.vel_max_xy` (so a diagonal isn't faster), vertical to −`vel_max_up`..`vel_max_down`.
3. a_sp = `vel_kp`·(v_sp − v) + I + `accel_n` (NaN = 0) − `vel_kd`·LPF(`VehicleState.accel_n`). D is on the measured acceleration (no kick on a setpoint step); its default gain is 0.
4. Specific force f = a_sp − [0, 0, g]. Limits, vertical first: horizontal |a_sp| ≤ `acc_max_xy`; −f_d within g·`thrust_min`/`hover_thrust` .. g·`thrust_max`/`hover_thrust`; then the horizontal part shrinks until the tilt is ≤ `tilt_max` and |f| fits under the thrust maximum.
5. Thrust axis z_B = −f/|f|. Heading: x_B = y_c × z_B with y_c = [−sin ψ, cos ψ, 0], so the setpoint's ZYX yaw (the heading `VehicleState` reports) is exactly ψ. ψ = `yaw_rad`, or, while that is NaN, the heading latched on the first NaN step and integrated with `yaw_rate`. `yaw_rate_ff` = `yaw_rate` (frame N down, as `AttitudeSetpoint` wants).
6. `thrust` = h·|f|/g, with h the setpoint's `hover_thrust` when usable, else `pos.hover_thrust` (the same h scales the collective limits in step 4), clamped to `thrust_min`..`thrust_max`. With `pos.thrust_proj` = 1 it is also scaled by the cosine between the commanded and the current thrust axis (off by default: the attitude loop is 4x faster, and the 2 m step loses only 7 cm of height without it).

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

u = kp·e + I − kd·LPF(d`rate_b`/dt) + FF, `torque_b` = clamp(u, −1, 1)

- D-term on the measurement (no kick on a setpoint step); feed-forward on the setpoint derivative. kff = kd gives the setpoint the response of a D-on-error controller. FF = kff·LPF(d`rate_b_sp`/dt), clamped to ±`ff_max` while `flags` bit1 is set (the attitude loop drives the setpoint). The clamp keeps the lead on ordinary setpoint motion and stops the steps of an outer loop (50 Hz `fsw_pos_ctrl`, stick steps) from driving motors to full scale for a few ms, where airmode lifts the collective with them (found by `harness_closed_loop`).
- I sums ki·e·dt, clamped to ±`rate.i_limit`, frozen per the AllocationStatus rule above and on all axes while `FlightMode.flags` bit4 (integrators_frozen) is set.
- Disarmed or `flags` bit0 clear: state reset, zero torque, thrust passed through. The first step after a reset seeds the derivative history (no D or FF kick).
- A non-finite input skips the step: zero torque, state untouched, counted in `nonfinite_count`.

## Allocation (`fsw_allocation`, `models/fsw/alloc_step.m`)
1 kHz, TorqueThrustDemand + FlightMode in, ICD-004 ActuatorCommand + AllocationStatus + AllocLog out. Rust counterpart `allocation`.

**Init** (`alloc_init.m`, at boot and on a parameter change, not in the loop): B (4×8) and the mixer M = Bᵀ(BBᵀ)⁻¹ (8×4) from ICD-005 `frame.motor_pos_b`, `motor_axis_b`, `motor_dir` and `prop.kq/kt`, through the same `motor_wrench` the plant uses. The thrust row is each motor's share of the total thrust along body −z, so tilted motors and an off-centre CG work too. Init fails (no flight) if B is rank deficient or a motor would lose thrust as the collective rises. One code path serves every frame: quad-X, quad-+, hex-X, octo-X and an off-centre CG are tested with parameter changes only.

**Step.** Motor thrust_norm t = c·d + k_rp·M_rp·τ_rp + k_y·M_y·τ_y + s·d, with d = M(:,1) the pure-collective direction (all ones on a symmetric frame) and every motor kept within [`tn_min`, 1]:
1. Collective c = `thrust`, clamped so that c·d alone fits.
2. Roll and pitch scale together by the largest k_rp ≤ 1 for which some allowed collective shift fits every motor, so the direction of the tilt correction is kept. Then yaw gets the largest k_y ≤ 1 that still fits. Roll/pitch have priority over yaw. Both are closed-form: each pair of motors gives one linear bound on k (at most 64 pairs).
3. s is the smallest shift that fits. The collective may always move down; at full throttle allocation gives up collective, not roll. With airmode (`flags` bit5) roll/pitch may also raise it, so they keep full authority at low and zero throttle. Yaw never raises it, so a yaw input can't make the vehicle climb (PX4 does the same). Without airmode the collective never rises above the demand: at zero throttle there is no authority below idle, so integrators can't spin up a landed vehicle.
4. Command u = (x − `idle`)/(1 − `idle`), with x the root of (1 − e)·x + e·x² = t and e = `prop.thrust_expo` (ICD-004). That inverts the ESC driver's idle offset and the thrust curve, so the motor makes the thrust allocation asked for.

- Disarmed: zero commands, `armed` false, state reset, nothing flagged.
- A non-finite demand repeats the previous step's commands, flags all four axes saturated (which freezes the rate integrators) and is counted in `nonfinite_count`. A thrust outside 0..1 is clamped, and a torque of any size is scaled.
- Airmode belongs to mode logic: bit5 is set only while its land detector says airborne (see Mode logic below).

## Autotune (`fsw_autotune`, `models/fsw/autotune_step.m`)
1 kHz, between the rate controller and allocation, in the same task. TorqueThrustDemand in and out (the same message plus the excitation during a run, untouched otherwise), with `VehicleState`, `FlightMode`, `ModeLogicStatus` and the previous step's `AllocLog`. `RateGains` and `AutotuneStatus` out. Rust counterpart `autotune`. Parameters `at` (`autotune_params.m`, ICD-005).

1. **Start.** Mode 8, armed, airborne, for `n_wait` samples with roll, pitch and yaw sticks under `stick_quiet`, throttle stick within `thr_quiet` of mid, body rates under `rate_quiet` and tilt under `tilt_quiet`. Any previous result is dropped.
2. **Excitation.** One axis at a time: roll, pitch, yaw. A sine `amp`·`amp_scale` is added to `torque_b` at each of seven frequencies (3 to 40 Hz). Each is a whole number of samples per period, and a dwell is a whole number of periods, so it starts and ends at zero. A dwell is `n_settle` samples, then two windows of `n_half` (all rounded up to whole periods). `n_gap` samples separate the axes. About 32 s in all.
3. **Identification.** Over each window, Fourier sums at the injected frequency of the delivered torque (`AllocLog.achieved`, paired with the rate of the same step) and of `rate_b` give G(jω) = Y/U. Both are taken at the frequency of the excitation, so the closed loop, the pilot's slow corrections and turbulence do not bias it. If the two windows disagree by more than `spread_max`, or the delivered sine is under `u_min`, the point is flown again, up to `max_retries` per axis.
4. **Fit** (`autotune_fit.m`, closed form). G = K/(s(τs + 1))·e^(−sTd). 1/|jωG|² = (1 + ω²τ²)/K² is linear in 1/K² and τ²/K², solved by least squares on the relative error. Td is then a least-squares line through the phase left after the motor lag. Refused outside `tau_min`..`tau_max`, `td_max` or `fit_err_max`.
5. **Gains** (`autotune_design.m`). Roll and pitch: kd = kp·τ, so the PD zero cancels the motor pole, with |L| = 1 at `fc_hz`; the crossover drops 20% at a time until the predicted margins meet `pm_min` and `gm_min_db`. Yaw: PI only, with the crossover where the phase margin is `pm_target`, capped at `fc_hz`. All axes: ki = kp·ωc/`ki_ratio`, kff = kd. Refused if kp is outside `gain_ratio` of the flying kp. Margins come from the model loop with the rate controller's D-term filter, on a 48-point grid. The fit and the design run in the one step that finishes an axis, with no iteration beyond these fixed limits (at most 8 designs, each 48 points, plus 24 bisection steps on yaw).
6. **Abort.** The excitation stops on the same step and the gains stay invalid: mode left or disarmed (a failsafe does this), a stick over `stick_abort`, rate over `rate_abort` or tilt over `tilt_abort`, a non-finite input, retries used up, a refused fit or design. A new run needs the mode left and entered again.

The flying gains never change in flight. ICD-005 allows gains to change during autotune, but this leaves the rate controller's interface alone, and a tune that went wrong costs nothing. The price is no in-flight check of the new gains: fly them and tune again to confirm.

## Mode logic (`fsw_mode_logic`, `models/fsw/mode_logic_step.m`)
500 Hz. ICD-001 `RcInput` and `BatteryStatus`, ICD-002 `VehicleState` and the previous step's `TorqueThrustDemand` in; `FlightMode`, `PositionSetpoint`, `AttitudeSetpoint` (ANGLE), `RateSetpoint` (ACRO) and `ModeLogicStatus` out. Rust counterpart `modes`. A plain step function with a switch on the active mode, not Stateflow, so it ports line by line. Parameters `ml` (`mode_logic_params.m`, ICD-005).

**Pilot input.** RC is good while `valid`, not `failsafe` and the mapped channels are finite. Roll, pitch, yaw and throttle go through two first-order low-passes at `rc_smooth_hz` (25 Hz, 10-90% in 28 ms), so a 50 Hz packet staircase doesn't reach the rate controller's feed-forward as steps; arming and the auto-disarm read the raw throttle. A bad RC holds the last sticks and switches; after `fs_rc_timeout_s` (0.5 s) it is an RC loss. The mode switch picks one of three `mode_slots` (default ANGLE, ALT_HOLD, POS_HOLD; ACRO, LAND and AUTOTUNE may be slotted). A 3-position nav switch has its own `nav_slots` (default off, POS_HOLD, RTL); a position whose slot isn't 0 overrides the mode switch. A failsafe action holds until the pilot moves either switch.

**Arming** on the arm switch's rising edge, only if every check passes (`ModeLogicStatus.arm_checks`, bit set = failing): 1 RC not good, 2 throttle above `arm_thr_max`, 4 attitude not valid, 8 tilt above `arm_tilt_max` (or no usable state), 16 filtered cell voltage below `batt_v_low`, 32 the requested mode can't be armed in (RTL, LAND, or its estimate requirement isn't met), 64 the switch hasn't been low since boot or the last disarm. Armed means landed, in the requested mode.

**Disarming**: the arm switch low (with good RC) at any time; an RC loss while landed; landed with the throttle low (or in RTL/LAND/FAILSAFE) for `disarm_land_s` (2 s) after a flight, or for `disarm_preflight_s` (10 s) if it never took off.

**Active mode.** The requested mode, degraded to what the estimate supports: POS_HOLD needs `pos_valid`, `vel_valid`, `alt_valid` and `att_valid`, else ALT_HOLD, else ANGLE; ALT_HOLD needs `alt_valid`; RTL needs position (else ALT_HOLD/ANGLE, the pilot keeps the sticks). A degraded mode reports reason 3 and returns to the request when the estimate does. A failsafe overrides it until the pilot moves the mode or nav switch with good RC:
- RC loss: RTL with position, else FAILSAFE (descend at `land_speed`, zero velocity or level, no position hold). Reason 1, which also overrides a running battery or fence action.
- Battery (filtered cell voltage, `batt_tau_s` 1 s, below a threshold for `batt_time_s` 2 s): `batt_v_low` → RTL (only with position, else just flagged), `batt_v_crit` → LAND. Each once per flight, so a pilot override sticks until the next threshold. Reason 2.
- Geofence: outside `fence_radius` from home or above `fence_alt` → RTL. Reason 4.
- An RTL failsafe that loses position becomes FAILSAFE. LAND and FAILSAFE outrank RTL.
- RTL: climb to `rtl_alt` above home if lower (holding position), return at that height (`fsw_pos_ctrl` limits the speed), hover `rtl_settle_s` over home, then LAND. Within `rtl_direct_radius` of home it lands at once. Once it has handed over to LAND it stays LAND even if the estimate drops out (an IMU clip on touchdown). Never an RTL take-off: RTL while landed is LAND.

**Setpoints.**
- ACRO: `rate_b_sp` = `acro_rate_max`·((1 − e)·x + e·x³) per axis after the deadband, stick forward = nose down. Collective from the throttle curve: 0 → 0, 0.5 → `ml.hover_thrust`, 1 → `thr_max`.
- ANGLE: the roll/pitch stick vector (length ≤ 1, so a diagonal isn't steeper) times `angle_max` is a tilt about the heading frame's axes; heading held at a setpoint integrated from the yaw stick and kept within `yaw_err_max` of the actual heading; `yaw_rate_ff` = the yaw stick rate. Same collective curve.
- ALT_HOLD and POS_HOLD, vertical: throttle within 0.5 ± `thr_deadband` brakes to below `hold_latch_vel`, then holds the height reached; outside it, a climb or descent rate up to `vel_max_up`/`vel_max_down`. While landed the throttle must be above the band to climb; otherwise it asks for full descent rate, which keeps the collective at `thrust_min`. Yaw: rate setpoint, heading held by `fsw_pos_ctrl`.
- ALT_HOLD, horizontal: the stick vector is an acceleration feed-forward of g·tan(|stick|·`alt_tilt_max`) in the heading frame, with the velocity setpoint set to the measured velocity, so the velocity loop adds nothing (centred sticks coast, like ANGLE). Above `pos.vel_max_xy` that velocity is clamped and the loop brakes.
- POS_HOLD, horizontal: the stick vector times `vel_max_xy` is a velocity in the heading frame; centred, it brakes then holds the position reached.
- LAND: descend at `land_speed`, holding the entry position while position is valid. FAILSAFE: the same with zero horizontal velocity.
- Ground contact, any mode with a descent commanded: once the land detector's timer has run `land_contact_s` (0.2 s), the horizontal position setpoint goes and the velocity setpoint is the measured velocity. The vehicle can't translate and the collective is low, so a position error would otherwise become a large tilt (found by `harness_closed_loop`: 35°, on the estimate).

- AUTOTUNE: the ALT_HOLD setpoints (ANGLE without `alt_valid`), so the sticks and the land detector behave as there. Not POS_HOLD: on `fsw_estimator` with noisy sensors the position loop puts torque spikes on the rate loop that swamp the excitation (see Open items). Centred sticks coast, as in ALT_HOLD, so the pilot corrects the drift.

**Land detector** (replaces the estimator's `on_ground` placeholder). Takeoff: climbed `takeoff_climb_m` above the landed height or faster than `takeoff_vz`, or (ACRO/ANGLE) a collective above `takeoff_thr_frac`·`ml.hover_thrust`, so airmode comes on as the pilot spools up. Landing: |v_d| < `land_vz_max`, horizontal speed < `land_vxy_max` and rates < `land_rate_max` for `land_time_s` (1 s), plus in ACRO/ANGLE a collective below `land_thr_frac`·`ml.hover_thrust`, and in the other modes a commanded descent above 0.1 m/s that isn't happening (v_d < 0.3 × the commanded rate). Landed sets bit4 (all integrators frozen) and clears bit5 (airmode).

**Hover-thrust estimate** (closes the open item below). While airborne for `hte_airborne_s` and the land detector's timer isn't running, with |accel_n(3)| < `hte_acc_max` and tilt < `hte_tilt_max`: h_meas = T·cos(tilt)·g/(g − a_d), with T the previous step's `TorqueThrustDemand.thrust`, low-passed with `hte_tau_s` (2 s) and clamped to `hte_min`..`hte_max`. Sent in `PositionSetpoint.hover_thrust` (NaN with `hte_enable` 0). It starts at `ml.hover_thrust` and is kept across flights. The manual throttle curve keeps the parameter, so the stick feel doesn't drift.

- A non-finite or degenerate `VehicleState` is treated as no estimate (last good heading kept), a non-finite channel as bad RC, a non-finite voltage as no battery reading, a non-finite thrust as no estimator update; each step with one is counted in `nonfinite_count`.
- Timers compare against limit − dt/2, so single and double precision agree to the step.

## ModeLogicStatus (500 Hz, telemetry and logging)
`t_us`; `mode_requested` u8; `rc_ok`, `rc_lost`; `arm_checks` u16 (bits above, 0 = ready to arm); `landed`; `batt_v_cell` f32 (filtered, V/cell); `batt_low`, `batt_crit`; `hover_thrust` f32 (estimate); `xy_hold`, `z_hold` (position/height latched); `rtl_phase` u8 (0 climb, 1 return, 2 settle, 3 handed to LAND); `sticks` [f32;4] (smoothed roll, pitch, yaw, throttle); `nonfinite_count` u32. Bus `ModeLogicStatus` in `models/fsw/mode_logic_buses.m`.

## Requirements (to verify in M2)
- Rate loop: bandwidth ≥ 15 Hz roll/pitch on the reference quad, phase margin ≥ 45°, gain margin ≥ 6 dB, with the modelled delay. The reference quad is now the 7" (it was written for a 5"); the 7" placeholders meet it in sim (2026-10-28, `fsw_rate_ctrl` test 10, 1.7 ms modelled delay): roll/pitch crossover 15.1 Hz, closed-loop bandwidth 24.6 Hz, phase margin 70°, gain margin 16.4 dB; yaw crossover 2.3 Hz, phase margin 54°, gain margin 27 dB. Revisit once the real frame's numbers are in.
- Attitude loop: 3-5x below rate-loop bandwidth. Met in sim (2026-10-28, `fsw_attitude_ctrl` tests 8 and 9, truth state, 7" placeholders, kp [20, 20, 3]): roll/pitch crossover 3.26 Hz (4.6x below the rate loop's 15.1 Hz), phase margin 75°, gain margin 19 dB, closed-loop bandwidth 4.6 Hz, 0.3° step rise 72 ms with no overshoot; yaw crossover 0.46 Hz, phase margin 81°, gain margin 17 dB. A 20° roll step settles in 0.27 s with 11% overshoot while allocation saturates roll 1.6% of the time (with the `ff_max` clamp, 2026-10-30; 0.175 s, 2.6% and 2.8% without it).
- Velocity loop: 3-5x below the attitude loop. Met in sim (2026-10-29, `fsw_pos_ctrl` test 12, truth state, 7" placeholders, `vel_kp` 5, `vel_ki` [1.5, 1.5, 2]): horizontal crossover 0.78 Hz (4.2x below the attitude loop's 3.26 Hz), phase margin 70°, gain margin 17.3 dB (17.7 with the test-only mixer), closed-loop bandwidth 1.13 Hz; vertical crossover 0.79 Hz, phase margin 70°, gain margin 22.8 dB.
- Position loop (`pos.kp` 1, about 0.16 Hz, 5x below the velocity loop), tests 9 to 11: a 2 m horizontal step rises (10-90%) in 1.9 s, settles to 5% in 3.0 s with no overshoot and loses 7 cm of height; a 1 m climb settles in 2.5 s with no overshoot; an 8.5 m diagonal holds the speed limit on the norm (4.7 m/s, limit 5) and stays within 6 mm of the straight line; a 2 m/s velocity step settles in 0.69 s with no overshoot.
- Disturbances, tests 13 and 15: with `hover_thrust` 20% high (low) the height error peaks at 0.18 m (0.33 m) and is under 5 cm after 5.6 s (6.9 s). 5 m/s of mean wind plus light Dryden turbulence, from rest: 0.32 m worst position error, 0.11 m worst and 0.04 m RMS after the first 8 s (the integrator holds 2.6 m/s² of drag).
- No velocity-integrator wind-up when the acceleration limits cut in (test 14, a 15 m step): no overshoot and the speed stays under the 5 m/s limit; with anti-windup off, 0.14 m of overshoot and 5.26 m/s.
- No integrator wind-up when allocation saturates. `fsw_rate_ctrl` test 12, re-run on `fsw_allocation` (2026-10-30): full-stick roll (15 rad/s) for 1 s at throttle 0.08 without airmode, where only about 0.15 of roll torque fits above idle, then release at hover throttle. Result: 2.8% overshoot during the stick, 4.8% after release, settled in 0.17 s. With anti-windup off: 8.5%, 8.5% and 0.48 s, with the integrator pinned at its 0.3 clamp. The test used to run at full throttle, where the test-only mixer clipped (0.3% / 0.18 s, 8.7% / 0.47 s without anti-windup). `fsw_allocation` lowers the collective there and delivers the roll, so roll doesn't saturate at full throttle any more.
- Allocation (`fsw_allocation` tests, 7" placeholders unless noted, 2026-10-30):
  - Exact in the linear range. Random demands through the plant's own ESC, thrust-curve and `motor_wrench` equations give the demanded thrust and torque to 1.6e-7 (quad-X 7"), with the same code for quad-X 5", quad-+, hex-X, octo-X and a CG 2 cm off-centre (test 2). The thrust curve inverts to 1.2e-7 for e = 0, 0.3 and 1 (test 5).
  - Desaturation, tested on 20,000 random demands on quad-X and hex-X (test 7). No motor ever leaves [`tn_min`, 1]. An axis that isn't flagged is delivered exactly. Roll/pitch keep their direction. The scales are the largest that fit.
  - Airmode at hover (test 9): a 0.5 rad/s roll step, whose feed-forward kick asks for about 1.0 of torque, rises in 19 ms with 3.4% overshoot. Without airmode it takes 48 ms with 4.6% overshoot and roll saturated 5x as often. The collective briefly rises by up to 0.35, and the height changes by 3 mm.
  - Zero throttle (test 10): with airmode a 1 rad/s roll step still rises in 78 ms (the motors start from idle; the motor lag is 45 ms). Without airmode the vehicle doesn't rotate, as designed.
  - Hex-X 7" with the quad's rate gains (test 11), only the parameters changed: 0.1 rad/s roll/pitch steps rise in 10 ms with 4% / 9% overshoot, yaw rises in 61 ms with 27% overshoot. Delivered collective within 1e-8 of the demand.
  - The Simulink model matches `alloc_step.m` exactly on 10 s of random inputs; single vs double 1.5e-6 (test 8). GRT code generation gives 554 lines with no doubles (test 12).

- Mode logic (`fsw_mode_logic` tests, 7" placeholders, from the ground, truth state unless noted, 2026-10-30):
  - Arming is refused for each failing check, and needs the switch's rising edge; the kill switch disarms on the same step; auto-disarm 10 s after arming without a takeoff and 2 s after a landing (tests 2, 3).
  - Every flight mode flies from the ground and back (tests 10 to 12): ANGLE hop, landing detected 0.95 s after touchdown; ALT_HOLD takeoff, height held within 2.4 cm while the roll stick is out, landed 0.90 s after touchdown, disarmed 2 s later; POS_HOLD forward stick 0.6 gives 2.86 m/s (target 2.96), 1.24 m braking distance after release, position held within 2.0 cm.
  - Airmode is never on while on the ground (every flight). In ACRO at zero throttle, armed on the ground with full roll stick for 1 s: no airmode, integrators frozen, motor commands under 4e-9, no tilt (test 15).
  - RC loss in POS_HOLD 9 m from home (test 13): RTL 0.500 s after the RC drops, climbs to the 8 m test RTL altitude, returns, lands 0.11 m from home, disarms.
  - Battery at 3.2 V/cell in ALT_HOLD over home (test 16): low-battery RTL at once becomes LAND (within 3 m of home), reason 2, landed and disarmed.
  - Bumpless engage (test 14): with `pos.hover_thrust` 20% low, ALT_HOLD → ANGLE (2 s, hover stick) → ALT_HOLD changes height by 5.3 cm with the hover-thrust estimate and 0.31 m without it. The estimate is within 0.3% of the true hover collective after 10 s of flight (time constant 2.1 s).
  - A whole mission on `fsw_estimator` (test 17): arm, ALT_HOLD takeoff, POS_HOLD, fly out, nav switch to RTL, land 0.14 m from home, disarm. Estimate within 3 cm of truth.
  - The Simulink model matches `mode_logic_step.m` on 40 s of scripted inputs that visit all eight modes: modes and flags identical, values within 1.2e-6; single vs double identical modes, values 2.9e-6 (test 9). GRT code generation gives 1484 lines with no doubles (test 18).

- Autotune (`fsw_autotune` tests, whole tunes from the ground on `fsw_estimator` with noisy sensors, 2026-10-30). 7" placeholders: K 495/496/47 (true 496/496/44), τ 45.0/45.4/48.8 ms (true 45), Td 1.7 ms, kp and kd within 2% of the hand tuning, no retries, 32 s, under 5.5° of tilt, 0.4 m of height. Measured with `fsw_rate_ctrl` test 10's multisine: 15.0 Hz, 70°, 16.5 dB roll/pitch; 1.8 Hz, 61°, 27 dB yaw.
  - Plants the default gains weren't tuned for, measured the same way, roll crossover and margins before and after: inertia ×2: 7.4 Hz/80°/22 dB, then 15.0/70/16.5. Inertia ×0.5: 29 Hz/52°/10.5 dB, then 15.0/70/16.4. Motor lag 70 ms: 10.1/69/20, then 14.9/70/16.5. Motor lag 25 ms: 26/62/11.8, then 15.1/71/16.3. Yaw phase margin 55° to 68° on all four (38° to 67° before). A hex-X, parameters only: 15.0 Hz, 70°, 16.5 dB.
  - A second tune on the ×2 inertia plant with the first tune's gains: kp within 2.4%, K within 0.5%. Abort on a stick: 15 ms after the stick passes `stick_abort`; on an RC loss: at the 0.5 s RC timeout, then the usual RTL.
  - 5 m/s of wind with light Dryden turbulence: roll K 4% high, kp 4% low, no retries. Slow pilot corrections (0.15 stick, 0.3 Hz): roll/pitch kp within 2%, yaw kp 19% off, one retry, margins still 45°/6 dB or better.
  - The Simulink model matches `autotune_step.m` exactly on 45 s of a tune with a retry and an abort; single vs double 2.2e-7 (test 8). GRT code generation gives 1216 lines with no doubles (test 16).
- Closed loop (`harness_closed_loop` tests, 7" quad-X and hex-X with the same gains, 2026-10-30): the standard mission (arm, takeoff, POS_HOLD, ANGLE and POS_HOLD steps on each axis, RTL, landing, disarm), same sticks, only parameters changed.
  - On truth, ideal sensors (tests 3 and 4): position held within 5 mm; a 0.3 stick in ANGLE gives 11.4° (commanded 11.4°) with t90 0.12 s and 7-10% overshoot; 0.6 stick in POS_HOLD gives 2.84 m/s (commanded 2.96). Landed 9 cm from home, touchdown 0.70 m/s, landing detected in 0.89 s, disarmed. Roll/pitch saturated under 0.05% of the flight.
  - On `fsw_estimator`, every sensor error on (tests 5 and 6, M3): same mode sequence. Hover wander 0.30 m, landing 1.6 m from home (GPS offset: position estimate error up to 2.5 m), landing detected in 1.0 s, on-ground tilt under 3°, hover-thrust estimate within 1%. Saturated 0.1% of the flight.
  - On the estimate in 3.6 m/s of mean wind with Dryden turbulence (test 7): same mode sequence, landing within 1.5 m of home, on-ground tilt up to 14° on the quad (9.5° on the hex) in the instant of touchdown.
  - The wiring matches the mode logic harness with zero difference in truth position and motor commands over 20 s on the estimate (test 2), with `fsw_autotune` in the path. A whole tune on the hex-X from the mode switch finishes with no abort, then RTL, landing and disarm (test 10).

## Open items
- [x] Whether to carry a `ControllerStatus` message: yes, `RateCtrlStatus` for the rate loop (2026-10-28). The outer loops get theirs when they are built.
- [x] Allocation needs airmode or desaturation: at the 7" hover thrust (thrust_norm ≈ 0.155) the low side has only ≈0.3 of normalized torque before motors hit idle, so a sharp 0.5 rad/s setpoint step would clip the motors on its feed-forward kick alone (≈1.0 on the first step). Done 2026-10-30 in `fsw_allocation`: roll/pitch-priority desaturation always, and airmode (`flags` bit5) to raise the collective. With airmode that step rises in 19 ms (48 ms without). The rate tests keep their 0.1 rad/s steps and airmode off, so their numbers stay comparable.
- [x] Mode logic (model 10) sets `flags` bit5 (airmode): only once airborne, never while landed. Done 2026-10-30 in `fsw_mode_logic`, with its own land detector (`fsw_mode_logic` tests 10 to 17 check it in flight).
- [x] Estimator tilt drift during a held tilt (found by `fsw_attitude_ctrl` test 13): the stage-1 gravity tilt reference pulled the estimate towards level while the vehicle held a bank and accelerated (5.2° estimate error, 24.5° true on a 20° step). Fixed 2026-10-28 with the estimator's tilt-error gate (ICD-002, `est.acc_err_*`): 0.08° estimate error, 20.1° true, 0.17 s settling. Cost: recovery from a forced 30° tilt + 90° heading error is about 0.5 s slower (`fsw_estimator` test 3: heading 4.9° after 5 s, was 3.2°).
- [x] Thrust in normalized units vs Newtons for the position loop: normalized (2026-10-29). `fsw_pos_ctrl` maps specific force to collective with one parameter, `pos.hover_thrust` (0.154 on the 7" placeholders, 1.0 kg·g / (4 · 15.9 N)), and the vertical integrator takes out its error (±20% tested). Newtons would need mass, kT and the thrust curve in the controller, and autotune or a hover-thrust estimator can trim `hover_thrust` later.
- [x] Hover-thrust estimate: a 20% `hover_thrust` error costs up to 0.33 m of height on enable and about 7 s to settle within 5 cm. Done 2026-10-30: `fsw_mode_logic` estimates it and sends it in `PositionSetpoint.hover_thrust`; the same error now costs 5.3 cm on a re-engage (0.31 m without, `fsw_mode_logic` test 14).
- [ ] `att_valid` goes true before the estimator has aligned: 3 s after boot the attitude error is 15° (4° of tilt), under 5° by 10 s. `att_valid` only needs `att_std_rad` < 10°; a tighter arming check belongs in mode logic; the standard mission just arms at 10 s.
- [x] AUTOTUNE (mode 8) flies as ANGLE until `fsw_autotune` (model 11) exists. Done 2026-10-30, see Autotune.
- [x] POS_HOLD on `fsw_estimator` with noisy sensors: torque demand 0.10 RMS, peaking at the ±1 clamp, against 0.004 RMS in ALT_HOLD. Most of it is the rate feed-forward differentiating the 50 Hz attitude setpoint: with `rate.kff` 0 it falls to 0.018 RMS, 0.14 peak. Earlier tests used ideal sensors, so nothing caught it. Done 2026-10-30: `rate.ff_max` in `harness_closed_loop`.
- [ ] Autotune's yaw result is the soft one: K 3% to 23% high with τ high to match (up to 28% at 70 ms lag), and kp varied 0.30 to 0.36 between runs on the same plant. Margins held on every plant. Roll and pitch K and τ stayed within 6% and 8% of the truth.
- [ ] Autotune tunes the rate loop only. If a tune lands well below `fc_hz`, the attitude gains need lowering by hand to stay 3-5x below it. The real vehicle's flexible modes aren't modelled; check the 40 Hz point against them, and bench-check `amp` before the first flight.
- [ ] Autotune isn't ported to Rust yet (M9); see "Rust scheduling".
- [ ] Failsafe reason 5 (sensor) is not raised yet; a sensor timeout shows up as an estimator validity drop (reason 3).
- [ ] Battery failsafe uses voltage only: no sag compensation from current, no capacity counting. RTL altitude and LAND assume flat ground at home height (no terrain, no rangefinder).
- [ ] Land detector thresholds are first guesses checked only in sim; re-check on the bench (props off) and in the first hovers.
