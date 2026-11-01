function cmd = test_stabilizer_step(t, kin, script, stab)
%TEST_STABILIZER_STEP TEST-ONLY truth-feedback stabilizer for estimator tests. NOT FSW.
%   Flies the plant on TRUTH (KinematicState) so the estimator can be tested
%   on scripted maneuvers before any FSW controller exists. It never sees
%   the estimator's output. Do not reuse it as a controller.
%
%   script (12x1): [pos_sp_n(3); yaw_sp; rate_mode; rate_sp_b(3); armed;
%                   acc_ff_n(3)]
%     rate_mode = 0: position hold on pos_sp (PD + acc_ff, horizontal
%       acceleration limited to stab.a_max), attitude from the thrust vector
%       and yaw_sp.
%     rate_mode = 1: track rate_sp_b, collective thrust holds altitude.
%   Mixer: per-motor thrust from [thrust; torque] by inverting the
%   motor_wrench geometry (same helper the plant uses), then the inverse of
%   the plant's ESC/motor map to a command in 0..1.
%#codegen
pos_sp = script(1:3);
yaw_sp = script(4);
rate_mode = script(5) > 0.5;
rate_sp = script(6:8);
armed = script(9) > 0.5;
acc_ff = script(10:12);

R = quat_to_dcm(kin.q_nb);            % R_NB
w = kin.omega_b;
g_n = [0; 0; stab.g];

% Position loop -> thrust vector in N
a_cmd = stab.kp_pos*(pos_sp - kin.pos_n) - stab.kd_pos*kin.vel_n + acc_ff;
ah = norm(a_cmd(1:2));
if ah > stab.a_max
    a_cmd(1:2) = a_cmd(1:2)*stab.a_max/ah;
end
T_n = stab.mass*(a_cmd - g_n);         % force the rotors must produce, N

if rate_mode
    w_sp = rate_sp;
    thrust = stab.mass*stab.g/max(R(3, 3), 0.5);
else
    % Desired attitude: body z along -T_n, heading yaw_sp.
    z_d = -T_n/norm(T_n);
    x_c = [cos(yaw_sp); sin(yaw_sp); 0];
    y_d = cross(z_d, x_c);
    y_d = y_d/norm(y_d);
    x_d = cross(y_d, z_d);
    R_d = [x_d, y_d, z_d];
    E = R_d.'*R - R.'*R_d;
    e_R = 0.5*[E(3, 2); E(1, 3); E(2, 1)];
    w_sp = -stab.k_att*e_R;
    thrust = max(-T_n.'*R(:, 3), 0);   % project onto the current body -z
end
tau = stab.J*(stab.k_rate*(w_sp - w)) + cross(w, stab.J*w);

% Mixer: B maps per-motor thrust to [thrust; Mx; My; Mz].
n = 4;
B = zeros(4, n);
for i = 1:n
    e = zeros(8, 1);
    e(i) = 1;
    [f, m] = motor_wrench(e, stab.kq_over_kt*e, stab.motor_pos_b, ...
        stab.motor_axis_b, stab.motor_dir, n);
    B(:, i) = [-f(3); m];
end
T = B\[thrust; tau];
T = min(max(T, 0), stab.t_max);

% Inverse motor map (plant_thrust_curve = 1): omega = sqrt(T/kt), linear ESC.
u_esc = sqrt(T/stab.kt)/stab.omega_max;
u = min(max((u_esc - stab.idle)/(1 - stab.idle), 0), 1);

cmd.t_us = uint64(round(t*1e6));
cmd.motor = single([u; zeros(4, 1)]);
cmd.num_motors = uint8(n);
cmd.armed = armed;
end
