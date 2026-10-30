function [s, out, status] = pos_ctrl_step(s, sp, vs, mode, pos)
%POS_CTRL_STEP One 50 Hz step of the position/velocity controller.
%   [s, out, status] = pos_ctrl_step(s, sp, vs, mode, pos)
%   s      controller state (pos_ctrl_state_init.m), returned updated
%   sp     ICD-003 PositionSetpoint (pos_n m, vel_n m/s, accel_n m/s^2,
%          yaw_rad, yaw_rate rad/s, hover_thrust; NaN = not given, see
%          below)
%   vs     ICD-002 VehicleState (uses q_nb, pos_n, vel_n, accel_n, the
%          validity flags and t_us)
%   mode   ICD-003 FlightMode (uses armed, flags bit2 vel_ctrl_enabled, bit3
%          pos_ctrl_enabled, bit4 integrators_frozen)
%   pos    parameters (pos_ctrl_params.m)
%   out    ICD-003 AttitudeSetpoint for vs.t_us
%   status PosCtrlStatus: setpoints, limit and anti-windup flags
%   Numeric outputs take the class of pos.dt: single in the model, double
%   when the numerics test runs this file in double.
%
%   Per axis (N frame): a finite pos_n is position control, vel_sp = kp*e_p
%   + vel_n (feed-forward, NaN = 0); a NaN pos_n makes vel_n the setpoint.
%   vel_sp is clamped (horizontal by norm, separate climb/descent limits),
%   then acc_sp = vel_kp*e_v + I + accel_n (feed-forward) - vel_kd*LPF(the
%   measured accel_n). The specific force f = acc_sp - [0; 0; g] is
%   limited vertical first (collective within thrust_min..max), then the
%   horizontal part shrinks until the tilt is within tilt_max and |f|
%   within thrust_max. The thrust axis is -f/|f|, the ZYX yaw yaw_rad (or
%   the held/integrated heading when it is NaN), and the collective
%   hover_thrust*|f|/g, with hover_thrust the setpoint's (mode logic's
%   estimate) when it is finite and within thrust_min..thrust_max, else
%   pos.hover_thrust. An integrator axis freezes while the limits cut
%   that axis and the velocity error pushes further into them.
%#codegen
dt = pos.dt;
c = @(v) cast(v, 'like', dt);
z3 = zeros(3, 1, 'like', dt);
g = c(9.80665);

% Hover collective: mode logic's estimate if usable, else the parameter.
hover = c(sp.hover_thrust);
if ~(isfinite(hover) && hover >= pos.thrust_min && hover <= pos.thrust_max)
    hover = pos.hover_thrust;
end

status.t_us = vs.t_us;
status.vel_sp = z3;
status.acc_sp = z3;
status.integ = s.integ;
status.pos_ctrl = false(3, 1);
status.vel_limited = false(3, 1);
status.acc_limited = false(3, 1);
status.frozen = false(3, 1);
status.degraded = false(3, 1);
status.tilt_rad = zeros('like', dt);
status.active = false;
status.nonfinite_count = s.nonfinite_count;

q = c(vs.q_nb);
nq = sqrt(q.'*q);
psi = zeros('like', dt);
if all(isfinite(q)) && nq > c(0.5)
    R = quat_to_dcm(q/nq);
    psi = atan2(R(2, 1), R(1, 1));    % current heading
else
    R = eye(3, 'like', dt);
end

% Neutral output: level at the current heading, zero collective.
out.t_us = vs.t_us;
out.q_nb_sp = yawQuat(psi);
out.yaw_rate_ff = zeros('like', dt);
out.thrust = zeros('like', dt);

%% Gate: disarmed or velocity control disabled -> reset, neutral output
enabled = mode.armed && bitand(mode.flags, uint16(4)) ~= 0;
if ~enabled
    n = s.nonfinite_count;
    s = pos_ctrl_state_init(pos);
    s.nonfinite_count = n;
    return
end
posEnabled = bitand(mode.flags, uint16(8)) ~= 0;
freezeAll = bitand(mode.flags, uint16(16)) ~= 0;

%% Guard: a non-finite input skips the step (level, hover collective)
p_sp = c(sp.pos_n);
v_sp_in = c(sp.vel_n);
a_ff = c(sp.accel_n);
yaw_in = c(sp.yaw_rad);
yaw_rate = c(sp.yaw_rate);
p = c(vs.pos_n);
v = c(vs.vel_n);
a_meas = c(vs.accel_n);
spIn = [p_sp; v_sp_in; a_ff; yaw_in; yaw_rate];
bad = any(isinf(spIn)) || any(isnan(p_sp) & isnan(v_sp_in)) || ...
    ~all(isfinite([q; p; v; a_meas])) || nq <= c(0.5);
if bad
    s.nonfinite_count = s.nonfinite_count + 1;
    status.nonfinite_count = s.nonfinite_count;
    if s.yaw_holding
        out.q_nb_sp = yawQuat(s.yaw_hold);
    end
    out.thrust = hover;
    return
end
a_ff(isnan(a_ff)) = 0;
if isnan(yaw_rate)
    yaw_rate = zeros('like', dt);
end
status.active = true;

%% First enabled step: seed the filter and the heading hold
if ~s.initialized
    s.initialized = true;
    s.integ = z3;                     % I = 0 is the hover collective
    s.acc_f = a_meas;
    s.yaw_holding = false;
end

%% Position -> velocity setpoint
posOk = [vs.pos_valid; vs.pos_valid; vs.alt_valid];
velOk = [vs.vel_valid; vs.vel_valid; true];   % vel_n(3) is baro + accel
posCtrl = posEnabled & ~isnan(p_sp) & posOk;
status.degraded = (posEnabled & ~isnan(p_sp) & ~posOk) | ~velOk;
v_ff = v_sp_in;
v_ff(isnan(v_ff)) = 0;
v_sp = v_ff;
for i = 1:3
    if posCtrl(i)
        v_sp(i) = pos.kp(i)*(p_sp(i) - p(i)) + v_ff(i);
    end
end
v_raw = v_sp;
vxy = sqrt(v_sp(1)^2 + v_sp(2)^2);
if vxy > pos.vel_max_xy
    v_sp(1:2) = v_sp(1:2)*(pos.vel_max_xy/vxy);
end
v_sp(3) = min(max(v_sp(3), -pos.vel_max_up), pos.vel_max_down);
status.vel_limited = v_sp ~= v_raw;

%% Velocity PID -> acceleration setpoint
e = v_sp - v;
e(~velOk) = 0;
alpha = dt/(dt + 1/(2*c(pi)*pos.vel_d_lpf_hz));
s.acc_f = s.acc_f + alpha*(a_meas - s.acc_f);
u = pos.vel_kp.*e + s.integ + a_ff - pos.vel_kd.*s.acc_f;
for i = 1:3
    if ~velOk(i)
        u(i) = a_ff(i);               % no horizontal velocity: feed-forward only
    end
end

%% Limits: vertical first, then horizontal (tilt, total thrust)
u_lim = u;
axy = sqrt(u(1)^2 + u(2)^2);
if axy > pos.acc_max_xy
    u_lim(1:2) = u(1:2)*(pos.acc_max_xy/axy);
end
f = u_lim - [0; 0; g];
fMin = g*pos.thrust_min/hover;
fMax = g*pos.thrust_max/hover;
f(3) = -min(max(-f(3), fMin), fMax);
fxy = sqrt(f(1)^2 + f(2)^2);
fxyMax = min(-f(3)*tan(pos.tilt_max), sqrt(max(fMax^2 - f(3)^2, zeros('like', dt))));
if fxy > fxyMax
    f(1:2) = f(1:2)*(fxyMax/fxy);
end
u_lim = f + [0; 0; g];
excess = u - u_lim;
status.acc_limited = abs(excess) > c(1e-6)*max(abs(u), ones('like', dt));

%% Integrator with anti-windup
frozen = ~velOk | (pos.vel_aw > 0 & status.acc_limited & e.*excess > 0);
if freezeAll
    frozen(:) = true;
end
for i = 1:3
    if ~frozen(i)
        s.integ(i) = min(max(s.integ(i) + pos.vel_ki(i)*e(i)*dt, ...
            -pos.vel_i_limit(i)), pos.vel_i_limit(i));
    end
end

%% Heading
if isfinite(yaw_in)
    yaw_sp = yaw_in;
    s.yaw_holding = false;
else
    if ~s.yaw_holding
        s.yaw_hold = psi;             % latch the current heading
        s.yaw_holding = true;
    end
    s.yaw_hold = wrapPi(s.yaw_hold + yaw_rate*dt);
    yaw_sp = s.yaw_hold;
end

%% Attitude and collective from the specific force
fn = sqrt(f.'*f);
zb = -f/fn;                           % body z (down) in N
% x_B perpendicular to the heading's horizontal y-axis, so the setpoint's
% ZYX yaw (the heading the estimator reports) is exactly yaw_sp.
yc = [-sin(yaw_sp); cos(yaw_sp); c(0)];
xb = cross(yc, zb);
nx = sqrt(xb.'*xb);
if nx < c(1e-3)
    % Thrust axis along yc (90 deg roll, past tilt_max): use the x-axis.
    yb = cross(zb, [cos(yaw_sp); sin(yaw_sp); c(0)]);
    yb = yb/sqrt(yb.'*yb);
    xb = cross(yb, zb);
else
    xb = xb/nx;
    yb = cross(zb, xb);
end
out.q_nb_sp = dcmToQuat([xb, yb, zb]);
out.yaw_rate_ff = yaw_rate;
thrust = hover*fn/g;
if pos.thrust_proj > 0
    thrust = thrust*max(zb.'*R(:, 3), zeros('like', dt));
end
out.thrust = min(max(thrust, pos.thrust_min), pos.thrust_max);

status.vel_sp = v_sp;
status.acc_sp = u_lim;
status.integ = s.integ;
status.pos_ctrl = posCtrl;
status.frozen = frozen;
status.tilt_rad = acos(min(max(zb(3), -ones('like', dt)), ones('like', dt)));
end

function q = yawQuat(psi)
% Level attitude at heading psi.
q = [cos(psi/2); zeros(2, 1, 'like', psi); sin(psi/2)];
end

function a = wrapPi(a)
a = atan2(sin(a), cos(a));
end

function q = dcmToQuat(R)
% Rotation matrix (N<-B, columns = body axes in N) -> unit quaternion,
% scalar first and >= 0 (Shepperd's method: divide by the largest term).
tr = R(1, 1) + R(2, 2) + R(3, 3);
d = [tr; R(1, 1); R(2, 2); R(3, 3)];
[~, k] = max(d);
switch k
    case 1
        w = sqrt(1 + tr)/2;
        q = [w; (R(3, 2) - R(2, 3))/(4*w); (R(1, 3) - R(3, 1))/(4*w); (R(2, 1) - R(1, 2))/(4*w)];
    case 2
        x = sqrt(1 + 2*R(1, 1) - tr)/2;
        q = [(R(3, 2) - R(2, 3))/(4*x); x; (R(1, 2) + R(2, 1))/(4*x); (R(1, 3) + R(3, 1))/(4*x)];
    case 3
        y = sqrt(1 + 2*R(2, 2) - tr)/2;
        q = [(R(1, 3) - R(3, 1))/(4*y); (R(1, 2) + R(2, 1))/(4*y); y; (R(2, 3) + R(3, 2))/(4*y)];
    otherwise
        z = sqrt(1 + 2*R(3, 3) - tr)/2;
        q = [(R(2, 1) - R(1, 2))/(4*z); (R(1, 3) + R(3, 1))/(4*z); (R(2, 3) + R(3, 2))/(4*z); z];
end
if q(1) < 0
    q = -q;
end
q = q/sqrt(q.'*q);
end
