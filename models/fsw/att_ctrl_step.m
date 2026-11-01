function [nonfinite_count, out, status] = att_ctrl_step(nonfinite_count, sp, vs, mode, att)
%ATT_CTRL_STEP One 500 Hz step of the attitude controller (tilt-priority P).
%   [nonfinite_count, out, status] = att_ctrl_step(nonfinite_count, sp, vs, mode, att)
%   nonfinite_count  steps skipped so far on a non-finite input (the only state)
%   sp     ICD-003 AttitudeSetpoint (q_nb_sp, yaw_rate_ff rad/s about N down,
%          thrust 0..1)
%   vs     ICD-002 VehicleState (uses q_nb and t_us)
%   mode   ICD-003 FlightMode (uses armed, flags bit1 att_ctrl_enabled)
%   att    parameters (att_ctrl_params.m)
%   out    ICD-003 RateSetpoint for vs.t_us
%   status AttCtrlStatus: the attitude error and the rate-limit flags
%   Numeric outputs take the class of att.dt: single in the model, double
%   when the numerics test runs this file in double.
%
%   Tilt first, yaw second (Brescianini, Hehn and D'Andrea, 2013): q_red is
%   the shortest rotation taking the body z-axis onto the setpoint's, so
%   q_red*q_nb has the right tilt and the current heading. Only a fraction
%   yaw_w = kp(3)/kp(1) of the remaining yaw is added back, and the yaw gain
%   is divided by yaw_w, so small errors see exactly kp per axis while a
%   big yaw error no longer bends the tilt path. Then
%   rate_b_sp = k.*2*vec(q_e) + yaw_rate_ff*(N down in B), clamped per axis.
%#codegen
dt = att.dt;
c = @(v) cast(v, 'like', dt);
z3 = zeros(3, 1, 'like', dt);

out.t_us = vs.t_us;
out.rate_b_sp = z3;
out.thrust = c(sp.thrust);

status.t_us = vs.t_us;
status.err_b = z3;
status.limited = false(3, 1);
status.active = false;
status.nonfinite_count = nonfinite_count;

%% Gate: disarmed or disabled -> zero rate (thrust passes through)
enabled = mode.armed && bitand(mode.flags, uint16(2)) ~= 0;
if ~enabled
    return
end

%% Guard: a non-finite input skips the step
q = c(vs.q_nb);
q_sp = c(sp.q_nb_sp);
yaw_ff = c(sp.yaw_rate_ff);
if ~isfinite(out.thrust)
    out.thrust = zeros('like', dt);
end
nq = sqrt(q.'*q);
nq_sp = sqrt(q_sp.'*q_sp);
if ~all(isfinite([q; q_sp; yaw_ff])) || nq < c(0.5) || nq_sp < c(0.5)
    nonfinite_count = nonfinite_count + 1;
    status.nonfinite_count = nonfinite_count;
    return
end
q = q/nq;
q_sp = q_sp/nq_sp;
status.active = true;

%% Reduced attitude: align the thrust axis first
R = quat_to_dcm(q);
R_sp = quat_to_dcm(q_sp);
ez = R(:, 3);                         % body z in N
ez_sp = R_sp(:, 3);                   % setpoint body z in N
cz = ez.'*ez_sp;
if cz < c(-0.9999)
    % 180 deg tilt error: the shortest rotation has no unique axis, so go
    % straight to the full setpoint.
    q_d = q_sp;
else
    q_red = [1 + cz; cross(ez, ez_sp)];
    q_red = q_red/sqrt(q_red.'*q_red);
    q_d_red = quat_mul(q_red, q);     % setpoint tilt, current heading
    % What is left is a pure rotation about body z by psi; keep yaw_w of it.
    q_mix = quat_mul(quat_conj(q_d_red), q_sp);
    if q_mix(1) < 0
        q_mix = -q_mix;
    end
    half_psi = atan2(q_mix(4), q_mix(1));
    yaw_w = yawWeight(att.kp);
    q_d = quat_mul(q_d_red, [cos(yaw_w*half_psi); c(0); c(0); sin(yaw_w*half_psi)]);
end

%% Error and P law
q_e = quat_mul(quat_conj(q), q_d);
if q_e(1) < 0
    q_e = -q_e;                       % the shorter way round
end
err = 2*q_e(2:4);
k = att.kp;
yaw_w = yawWeight(att.kp);
if yaw_w > c(1e-4)
    k(3) = k(3)/yaw_w;
end
w = k.*err + yaw_ff*R(3, :).';        % R(3,:)' = N down axis in B
lim = att.rate_limit;
out.rate_b_sp = min(max(w, -lim), lim);

status.err_b = err;
status.limited = abs(w) > lim;
end

function w = yawWeight(kp)
% Fraction of the yaw error kept after the tilt correction.
w = min(max(kp(3)/max(kp(1), cast(1e-6, 'like', kp)), zeros('like', kp)), ones('like', kp));
end
