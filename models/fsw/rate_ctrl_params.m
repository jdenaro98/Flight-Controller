function rate = rate_ctrl_params()
%RATE_CTRL_PARAMS Tunable parameters for fsw_rate_ctrl (ICD-005 group `rate`).
%   rate = rate_ctrl_params() returns the struct the model reads as the base
%   workspace variable `rate`. Everything is single (flight core). Gains act
%   on normalized torque (ICD-003): torque 1 on an axis is the moment from
%   moving every motor's thrust by half of full thrust in the direction
%   that helps that axis.
%
%   Starting gains for the 7" quad placeholders (plant_params('7in'),
%   propulsion_params('quad_x_7in')), from the loop model
%   L = C(s)*K/s*1/(tau*s + 1)*exp(-s*Td) with K = tau_max/J (about 500
%   rad/s^2 roll/pitch, 44 yaw), tau = 45 ms and Td = 1.7 ms:
%     roll/pitch: 15 Hz crossover, 72 deg phase margin, 17 dB gain margin
%     yaw:        2.3 Hz crossover, 51 deg phase margin
%   kd/kp is about the motor lag, so the PD zero cancels the motor pole.
s = @single;

rate.kp = s([0.19; 0.19; 0.4]);       % per (rad/s)
rate.ki = s([0.6; 0.6; 0.4]);         % per rad
rate.kd = s([0.0085; 0.0085; 0]);     % per (rad/s^2), on the measured rate
% Feed-forward on the filtered setpoint derivative, per (rad/s^2). kff = kd
% gives the setpoint the response a D-on-error controller would have,
% without differentiating the gyro noise twice; 0 turns it off.
rate.kff = s([0.0085; 0.0085; 0]);
rate.dterm_lpf_hz = s(100);           % Hz, first-order low-pass on the D-term
rate.ff_lpf_hz = s(50);               % Hz, first-order low-pass on the FF derivative
% Clamp on the FF term while the attitude loop drives the setpoint (flags
% bit1). Its setpoint moves in steps (50 Hz position loop, stick steps), and
% unclamped each step drives the motors to full scale for a few ms; airmode
% then lifts the collective (a hex climbed 1 m/s from a stick step in
% harness_closed_loop). ACRO's smoothed stick keeps the full lead.
rate.ff_max = s(0.15);                % normalized torque
rate.i_limit = s([0.3; 0.3; 0.3]);    % normalized torque, integrator clamp

rate.dt = s(1e-3);                    % s, base rate 1 kHz
end
