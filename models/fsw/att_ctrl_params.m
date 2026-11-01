function att = att_ctrl_params()
%ATT_CTRL_PARAMS Tunable parameters for fsw_attitude_ctrl (ICD-005 group `att`).
%   att = att_ctrl_params() returns the struct the model reads as the base
%   workspace variable `att`. Everything is single (flight core).
%
%   Starting gains for the 7" quad placeholders, sized on the outer loop
%   L = kp/s * T_rate(s) * exp(-s*1.5 ms), with T_rate the closed rate loop
%   from rate_ctrl_params.m (22 Hz bandwidth roll/pitch, 3.9 Hz yaw) and
%   1.5 ms for the 500 Hz hold plus one rate step:
%     roll/pitch kp 20: 3.3 Hz crossover, 74 deg phase margin, 18.5 dB gain
%                       margin, 4.7 Hz closed-loop bandwidth, no overshoot
%     yaw kp 3:         0.5 Hz crossover, 80 deg phase margin
%   That is 3-5x below the rate loop, as ICD-003 asks.
s = @single;

att.kp = s([20; 20; 3]);              % rad/s per rad of attitude error
% Clamp on the rate setpoint (after the yaw feed-forward), rad/s. Angle mode
% values: about 200 deg/s roll/pitch, 85 deg/s yaw.
att.rate_limit = s([3.5; 3.5; 1.5]);

att.dt = s(2e-3);                     % s, 500 Hz (ICD-000)
end
