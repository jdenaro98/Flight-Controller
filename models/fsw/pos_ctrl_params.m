function pos = pos_ctrl_params()
%POS_CTRL_PARAMS Tunable parameters for fsw_pos_ctrl (ICD-005 groups `pos`, `vel`).
%   pos = pos_ctrl_params() returns the struct the model reads as the base
%   workspace variable `pos`. Everything is single (flight core). The
%   velocity-loop gains live here too, as pos.vel_* (ICD-005 vel.*), so the
%   step takes one parameter struct.
%
%   Starting gains for the 7" quad placeholders, sized on the velocity loop
%   L = vel_kp/s * T_att(s) * exp(-s*30 ms), with T_att the closed attitude
%   loop (4.6 Hz bandwidth, about 35 ms lag) and 30 ms for the 50 Hz hold
%   and the rate transitions:
%     vel_kp 5:  0.8 Hz crossover, about 65 deg phase margin
%     vel_ki:    integrator zero at 0.3 rad/s, a few degrees of phase
%     kp 1:      0.16 Hz position crossover, 5x below the velocity loop
%   Vertical uses the same numbers through the motor lag (45 ms). Measured
%   in closed loop (test_fsw_pos_ctrl test 12): 0.78 Hz, 70 deg, 17.7 dB
%   horizontal; 0.79 Hz, 70 deg, 22.8 dB vertical.
s = @single;

pos.kp = s([1; 1; 1]);                % 1/s, (m/s) per m of position error
pos.vel_kp = s([5; 5; 5]);            % 1/s, (m/s^2) per (m/s) of velocity error
pos.vel_ki = s([1.5; 1.5; 2]);        % 1/s^2, integrator gain
% D on the measured acceleration (VehicleState.accel_n), m/s^2 per m/s^2
% of filtered acceleration; 0 turns it off.
pos.vel_kd = s([0; 0; 0]);
pos.vel_d_lpf_hz = s(5);              % Hz, first-order low-pass on accel_n for the D-term
% m/s^2, integrator clamp: xy holds about 8 m/s of steady wind (2.6 m/s^2
% at 5 m/s on the 7" placeholders), z a 20% hover-thrust error and more.
pos.vel_i_limit = s([4; 4; 4]);
% Anti-windup on (1) or off (0). Off only so the tests can show what it does.
pos.vel_aw = s(1);

pos.vel_max_xy = s(5);                % m/s, horizontal speed limit (norm)
pos.vel_max_up = s(3);                % m/s, climb limit
pos.vel_max_down = s(1.5);            % m/s, descent limit (gentler: own downwash)
pos.acc_max_xy = s(5);                % m/s^2, horizontal acceleration limit (norm)
pos.tilt_max = s(deg2rad(35));        % rad, limit on the thrust-axis tilt

% Collective, normalized (ICD-003). hover_thrust maps specific force to it:
% thrust = hover_thrust*|f|/g. 7" placeholders: 1.0 kg*g/(4*15.9 N) = 0.154.
pos.hover_thrust = s(0.154);
pos.thrust_min = s(0.05);             % keeps the motors spinning and some attitude authority
pos.thrust_max = s(0.5);              % leaves torque headroom above 3 g of climb
% Scale thrust by the cosine between the commanded and the current thrust
% axis (1), or command |f| regardless of the current attitude (0).
pos.thrust_proj = s(0);

pos.dt = s(0.02);                     % s, 50 Hz (ICD-000)
end
