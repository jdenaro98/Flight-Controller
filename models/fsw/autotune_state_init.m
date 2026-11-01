function s = autotune_state_init(at)
%AUTOTUNE_STATE_INIT Initial autotune state (all of it, in one struct).
%   s = autotune_state_init(at). Numeric fields take the class of at.dt
%   (single in the model, double in the numerics test). The model holds s
%   in one Unit Delay (bus AutotuneState, made by autotune_buses.m).
z = zeros('like', at.dt);
z3 = zeros(3, 1, 'like', at.dt);
nf = numel(at.periods);

s.state = uint8(0);                   % 0 idle, 1 wait, 2 run, 3 done, 4 aborted
s.abort_reason = uint8(0);
s.quiet_n = uint32(0);                % samples of quiet flight so far

% Stepped sine
s.axis = uint8(1);                    % 1 roll, 2 pitch, 3 yaw
s.fi = uint8(1);                      % frequency point
s.n = uint32(0);                      % samples into this dwell
s.gap_n = uint32(0);                  % samples of gap left
s.retries = uint8(0);                 % frequency points retried on this axis
s.spread = z;                         % |G1 - G2|/|G| of the last point
s.sine_prev = false;                  % last step's sample belongs to the dwell
s.gyro_prev = z3;                     % body rate of the last step (pairs with AllocLog)

% Fourier sums of the delivered torque and the body rate over the two
% halves of the window: [u cos; u sin; y cos; y sin]
s.sum1 = zeros(4, 1, 'like', at.dt);
s.sum2 = zeros(4, 1, 'like', at.dt);

% Frequency response of this axis, torque to body rate
s.g_re = zeros(nf, 1, 'like', at.dt);
s.g_im = zeros(nf, 1, 'like', at.dt);

% Results per axis
s.K = z3;                             % rad/s^2 per unit normalized torque
s.tau = z3;                           % s, motor lag
s.td = z3;                            % s, loop delay
s.fit_err = z3;
s.fc_pred = z3;                       % Hz, predicted crossover
s.pm_pred = z3;                       % rad, predicted phase margin
s.gm_pred = z3;                       % dB, predicted gain margin
s.kp = z3;
s.ki = z3;
s.kd = z3;
s.gains_valid = false;

s.nonfinite_count = uint32(0);
end
