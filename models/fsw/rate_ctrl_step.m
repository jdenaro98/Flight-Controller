function [s, out, status] = rate_ctrl_step(s, sp, vs, mode, alloc, rate)
%RATE_CTRL_STEP One 1 kHz step of the body-rate controller (PID per axis).
%   [s, out, status] = rate_ctrl_step(s, sp, vs, mode, alloc, rate)
%   s      controller state (rate_ctrl_state_init.m), returned updated
%   sp     ICD-003 RateSetpoint (rate_b_sp rad/s, thrust 0..1)
%   vs     ICD-002 VehicleState (uses rate_b and t_us)
%   mode   ICD-003 FlightMode (uses armed, flags bit0 rate_ctrl_enabled,
%          flags bit4 integrators_frozen)
%   alloc  ICD-003 AllocationStatus from the previous step (saturated: roll,
%          pitch, yaw, thrust)
%   rate   parameters (rate_ctrl_params.m)
%   out    ICD-003 TorqueThrustDemand for vs.t_us
%   status RateCtrlStatus: the P, I, D and FF terms and the freeze flags
%   Numeric outputs take the class of rate.dt: single in the model, double
%   when the numerics test runs this file in double.
%
%   u = kp*e + I - kd*d(rate)/dt + kff*d(sp)/dt, clamped to +/-1 (the FF
%   term to +/-ff_max first while the attitude loop drives it), with
%   e = sp - rate. The D-term acts on the measured rate (no kick on a
%   setpoint step); both derivatives pass a first-order low-pass. The
%   integrator holds ki*e*dt sums (so a gain change doesn't jump the
%   output), is clamped to +/-i_limit, and is frozen on an axis that
%   allocation reported saturated while the error pushes further into it.
%#codegen
dt = rate.dt;
c = @(v) cast(v, 'like', dt);
z3 = zeros(3, 1, 'like', dt);

out.t_us = vs.t_us;
out.torque_b = z3;
out.thrust = c(sp.thrust);

status.t_us = vs.t_us;
status.p = z3;
status.i = z3;
status.d = z3;
status.ff = z3;
status.frozen = false(3, 1);
status.clamped = false(3, 1);
status.active = false;
status.nonfinite_count = s.nonfinite_count;

%% Gate: disarmed or disabled -> reset, zero torque (thrust passes through)
enabled = mode.armed && bitand(mode.flags, uint16(1)) ~= 0;
if ~enabled
    s = rate_ctrl_state_init(rate);
    s.nonfinite_count = status.nonfinite_count;
    return
end

%% Guard: a non-finite input skips the step and leaves the state alone
w = c(vs.rate_b);
w_sp = c(sp.rate_b_sp);
if ~all(isfinite([w; w_sp]))
    s.nonfinite_count = s.nonfinite_count + 1;
    status.nonfinite_count = s.nonfinite_count;
    if ~isfinite(out.thrust)
        out.thrust = zeros('like', dt);
    end
    return
end
if ~isfinite(out.thrust)
    out.thrust = zeros('like', dt);
end
status.active = true;

if ~s.initialized
    % First step after a reset: no derivative history, so no kick.
    s.rate_prev = w;
    s.sp_prev = w_sp;
    s.initialized = true;
end

%% P, D on measurement, FF on the setpoint derivative
e = w_sp - w;
p = rate.kp.*e;

wd = c(2*pi)*rate.dterm_lpf_hz*dt;
s.d_f = s.d_f + wd/(1 + wd)*((w - s.rate_prev)/dt - s.d_f);
d = -rate.kd.*s.d_f;

wf = c(2*pi)*rate.ff_lpf_hz*dt;
s.ff_f = s.ff_f + wf/(1 + wf)*((w_sp - s.sp_prev)/dt - s.ff_f);
ff = rate.kff.*s.ff_f;
if bitand(mode.flags, uint16(2)) ~= 0
    ff = min(max(ff, -rate.ff_max), rate.ff_max);
end

%% Integrator with anti-windup
freeze_all = bitand(mode.flags, uint16(16)) ~= 0;
frozen = false(3, 1);
for k = 1:3
    pushing = alloc.saturated(k) && e(k)*s.u_prev(k) > 0;
    frozen(k) = freeze_all || pushing;
    if ~frozen(k)
        s.integ(k) = min(max(s.integ(k) + rate.ki(k)*e(k)*dt, -rate.i_limit(k)), rate.i_limit(k));
    end
end

%% Sum and clamp
u = p + s.integ + d + ff;
s.u_prev = u;
out.torque_b = min(max(u, -ones('like', dt)), ones('like', dt));

s.rate_prev = w;
s.sp_prev = w_sp;

status.p = p;
status.i = s.integ;
status.d = d;
status.ff = ff;
status.frozen = frozen;
status.clamped = abs(u) > 1;
end
