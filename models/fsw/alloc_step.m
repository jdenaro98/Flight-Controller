function [s, cmd, status, log] = alloc_step(s, demand, mode, alloc)
%ALLOC_STEP One 1 kHz step of control allocation (torque/thrust -> motors).
%   [s, cmd, status, log] = alloc_step(s, demand, mode, alloc)
%   s       allocation state (alloc_state_init.m), returned updated
%   demand  ICD-003 TorqueThrustDemand (normalized torque_b, thrust 0..1)
%   mode    ICD-003 FlightMode (uses armed, flags bit5 airmode)
%   alloc   parameters (alloc_params.m; B, M, tn_min from alloc_init.m)
%   cmd     ICD-004 ActuatorCommand for demand.t_us
%   status  ICD-003 AllocationStatus (saturated: roll, pitch, yaw, thrust),
%           read by the rate controller on its next step
%   log     AllocLog: per-motor thrust_norm, the delivered [thrust;
%           torque_b], the desaturation scales and collective shift
%   Numeric outputs take the class of alloc.dt: single in the model, double
%   when the numerics test runs this file in double.
%
%   Motor thrust_norm t = c*d + k_rp*M(:,2:3)*tau_rp + k_y*M(:,4)*tau_y
%   + shift*d, with d = M(:,1) the pure-collective direction and every t_i
%   within [tn_min, 1]:
%   1. The collective c is clamped so that c*d fits.
%   2. Roll and pitch are scaled together by the largest k_rp <= 1 for
%      which some allowed collective shift fits every motor (the direction
%      of the tilt correction is kept). Then yaw gets the largest k_y <= 1
%      that still fits: roll/pitch have priority over yaw.
%   3. The shift is the smallest one that fits. The collective may always
%      move down. Airmode on: roll/pitch may also move it up, so their full
%      authority survives at zero and full throttle; yaw never raises it
%      further (no climb from a yaw input). Airmode off: never up (at zero
%      throttle there is no authority below idle, so integrators can't spin
%      up a landed vehicle).
%   4. thrust_norm -> command by the inverse of the thrust curve
%      (thrust_expo) and the driver's idle offset, so the plant sees the
%      thrust allocation asked for (ICD-004).
%   An axis whose demand was scaled down, or a collective that was clamped
%   or shifted, is reported saturated.
%#codegen
dt = alloc.dt;
c = @(v) cast(v, 'like', dt);
one = ones('like', dt);
z8 = zeros(8, 1, 'like', dt);
act = alloc.active;
tol = c(1e-6);

cmd.t_us = demand.t_us;
cmd.motor = z8;
cmd.num_motors = alloc.num_motors;
cmd.armed = mode.armed;

status.t_us = demand.t_us;
status.saturated = false(4, 1);

log.t_us = demand.t_us;
log.thrust_norm = z8;
log.achieved = zeros(4, 1, 'like', dt);
log.rp_scale = one;
log.yaw_scale = one;
log.thrust_shift = zeros('like', dt);
log.airmode = bitand(mode.flags, uint16(32)) ~= 0;
log.active = false;
log.nonfinite_count = s.nonfinite_count;

%% Gate: disarmed -> reset, zero commands (the driver outputs its disarmed value)
if ~mode.armed
    s = alloc_state_init(alloc);
    s.nonfinite_count = log.nonfinite_count;
    return
end

%% Guard: a non-finite demand repeats the last commands
v = c([demand.thrust; demand.torque_b]);     % [thrust; roll; pitch; yaw]
if ~all(isfinite(v))
    s.nonfinite_count = s.nonfinite_count + 1;
    log.nonfinite_count = s.nonfinite_count;
    cmd.motor = s.u_prev;
    status.saturated = true(4, 1);          % freeze the rate integrators
    return
end
log.active = true;
airmode = log.airmode;
lo = alloc.tn_min;
hi = one;
d = alloc.M(:, 1);

%% 1. Collective that fits on its own
c_lo = zeros('like', dt);
c_hi = one;
for i = 1:8
    if act(i)
        c_lo = max(c_lo, lo/d(i));
        c_hi = min(c_hi, hi/d(i));
    end
end
th = min(max(v(1), c_lo), c_hi);
t = th*d;

%% 2. Roll/pitch, then yaw, each scaled to fit
% s_max caps the upward shift: none without airmode; for yaw, only what
% roll/pitch already needed.
s_max = zeros('like', dt);
if airmode
    s_max = Inf('like', dt);
end
v_rp = alloc.M(:, 2:3)*v(2:3);
k_rp = desatGain(t, v_rp, d, lo, hi, s_max, act);
t = t + k_rp*v_rp;
if airmode
    s_max = max(shiftRange(t, d, lo, hi, act), zeros('like', dt));
end
v_y = alloc.M(:, 4)*v(4);
k_y = desatGain(t, v_y, d, lo, hi, s_max, act);
t = t + k_y*v_y;

%% 3. Smallest collective shift that fits every motor
[s_lo, s_hi] = shiftRange(t, d, lo, hi, act);
shift = min(max(zeros('like', dt), s_lo), min(s_hi, s_max));
t = min(max(t + shift*d, lo), hi);
t(~act) = 0;

%% 4. Inverse thrust curve and idle offset: thrust_norm -> command 0..1
% x solves (1-e)*x + e*x^2 = t (the stable root, also right for e = 0).
e = alloc.thrust_expo;
den = (1 - e) + sqrt((1 - e)^2 + 4*e*t);
x = 2*t./max(den, eps('like', dt));
u = min(max((x - alloc.idle)/(1 - alloc.idle), zeros('like', dt)), one);
u(~act) = 0;

cmd.motor = u;
s.u_prev = u;

status.saturated = [k_rp < 1 && v(2) ~= 0; k_rp < 1 && v(3) ~= 0; ...
    k_y < 1 && v(4) ~= 0; th ~= v(1) || abs(shift) > tol];

log.thrust_norm = t;
log.achieved = alloc.B*t;
log.rp_scale = k_rp;
log.yaw_scale = k_y;
log.thrust_shift = shift;
end

function k = desatGain(t, v, d, lo, hi, s_max, act)
% Largest k in [0, 1] for which t + k*v + shift*d fits [lo, hi] on every
% active motor for some shift <= s_max (Inf: any shift). In shift units
% motor i allows shift <= (hi - t_i - k*v_i)/d_i and motor j needs
% shift >= (lo - t_j - k*v_j)/d_j: each pair (i, j), and each j against
% s_max, is one linear bound on k.
k = ones('like', t);
z = zeros('like', t);
for i = 1:8
    if ~act(i)
        continue
    end
    up = (hi - t(i))/d(i);
    for j = 1:8
        if ~act(j)
            continue
        end
        a = v(i)/d(i) - v(j)/d(j);
        if a > 0
            k = min(k, max((up - (lo - t(j))/d(j))/a, z));
        end
    end
    if isfinite(s_max) && v(i) < 0
        k = min(k, max((t(i) - lo + s_max*d(i))/(-v(i)), z));
    end
end
end

function [s_lo, s_hi] = shiftRange(t, d, lo, hi, act)
% Collective shifts that bring every active motor of t + shift*d into
% [lo, hi]: shift in [s_lo, s_hi] (empty if s_lo > s_hi).
s_lo = -Inf('like', t);
s_hi = Inf('like', t);
for i = 1:8
    if act(i)
        s_lo = max(s_lo, (lo - t(i))/d(i));
        s_hi = min(s_hi, (hi - t(i))/d(i));
    end
end
end
