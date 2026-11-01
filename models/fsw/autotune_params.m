function at = autotune_params(rate)
%AUTOTUNE_PARAMS Tunable parameters for fsw_autotune (ICD-005 group `at`).
%   at = autotune_params(rate) returns the struct the model reads as the
%   base workspace variable `at`. rate (rate_ctrl_params.m, the default) is
%   the gain set flying: the gain bounds are ratios of it, and fsw_autotune
%   needs its D-term filter to predict the margins of the gains it computes.
%   Everything is single (flight core) except the integer counts.
%
%   Excitation: a stepped sine on one axis at a time, added to the
%   rate controller's torque demand. Each frequency is a whole number of
%   samples per period, so the sine ends exactly at zero and the Fourier
%   sums reject DC, harmonics and anything not at that frequency.
if nargin < 1
    rate = rate_ctrl_params();
end
s = @single;

at.dt = s(1e-3);                      % s, 1 kHz with the rate controller

% Stepped sine: samples per period, 3, 4.5, 6.5, 10, 16.1, 25, 40 Hz. The
% band starts near the motor pole (3.5 Hz on the 7") and reaches where the
% delay shows in the phase. Below crossover the loop cancels most of the
% sine (delivered torque = sine/(1 + L)), so the low points get more.
at.periods = uint16([333; 222; 154; 100; 62; 40; 25]);
at.amp = s([0.06; 0.06; 0.2]);        % normalized torque, sine amplitude per axis
at.amp_scale = s([3; 2.2; 1.5; 1; 1; 1; 1]);    % multiplier per frequency point
at.n_settle = uint32(300);            % samples the loop settles before the sums (rounded up to whole periods)
at.n_half = uint32(500);              % samples in each half of the sum window (rounded up to whole periods)
at.n_gap = uint32(500);               % samples of no excitation between axes
at.n_wait = uint32(1000);             % samples of quiet flight before it starts

% Start and abort conditions
at.stick_quiet = s(0.05);             % stick (roll, pitch, yaw) below this to start
at.thr_quiet = s(0.12);               % throttle stick within this of mid to start
at.stick_abort = s(0.3);              % stick above this aborts: the pilot takes it back
at.rate_quiet = s(0.5);               % rad/s, body rates below this to start
at.rate_abort = s(6);                 % rad/s, body rate above this aborts
at.tilt_quiet = s(deg2rad(15));       % rad, tilt below this to start
at.tilt_abort = s(deg2rad(35));       % rad, tilt above this aborts

% Identification: checks on each frequency point and on the fit
at.u_min = s(2e-4);                   % normalized torque, least sine in the delivered torque
at.spread_max = s(0.2);               % |G1 - G2|/|G| between the two halves of the window
at.max_retries = uint8(6);            % frequency points retried per axis before aborting
at.tau_min = s(0.005);                % s, plausible motor lag
at.tau_max = s(0.3);
at.td_max = s(0.02);                  % s, plausible loop delay
at.fit_err_max = s(0.15);             % RMS relative error of the fit, over the frequency points

% Gain design. Roll and pitch: PD zero on the motor pole (kd = kp*tau, the
% rule rate_ctrl_params.m was hand-tuned with), crossover fc_hz, lowered
% until the predicted margins hold. Yaw: no D (use_d = 0, yaw authority is
% small and the D-term would be all noise), crossover where the phase
% margin is pm_target. ki = kp*wc/ki_ratio; kff = kd.
at.use_d = s([1; 1; 0]);
at.fc_hz = s([15; 15; 15]);           % Hz, target (D axes), upper limit (yaw)
at.pm_target = s(deg2rad(54));        % rad, yaw phase margin
at.pm_min = s(deg2rad(50));           % rad, least predicted phase margin
at.gm_min_db = s(8);                  % dB, least predicted gain margin
at.ki_ratio = s([30; 30; 14]);        % crossover / (ki/kp)
at.gain_ratio = s(5);                 % new kp within this ratio of the flying kp
at.kp0 = rate.kp;                     % the flying kp
at.dterm_lpf_hz = rate.dterm_lpf_hz;  % Hz, the rate controller's D-term filter
end
