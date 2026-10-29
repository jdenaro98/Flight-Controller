function x = estimator_state_init(est)
%ESTIMATOR_STATE_INIT Initial estimator state (all of it, in one struct).
%   x = estimator_state_init(est). Numeric fields take the class of est.g
%   (single in the model, double in the numerics test). The model holds x in
%   one Unit Delay (bus EstimatorState, made by estimator_buses.m).
z = @(n) zeros(n, 1, 'like', est.g);
big = cast(1e3, 'like', est.g);       % "no sample for a long time"

% Attitude
x.att_ok = false;                     % initialized from accel + mag
x.q = cast([1; 0; 0; 0], 'like', est.g);
x.bias = z(3);                        % gyro bias estimate, body
x.att_std = est.att_std_max;          % 1-sigma tilt, rad
x.boost = z(1);                       % s left of the post-clip gain boost
x.clip_hold = z(1);                   % s left of att_valid = false after a clip
x.mag_ok = false;                     % last mag sample passed the gates
x.acc_err_t = z(1);                   % s the gravity tilt error has been above acc_err_lo

% Latest aiding samples (held between arrivals). The last-seen time stamps
% start at intmax so a first sample with t_us = 0 still counts as new.
none = intmax('uint64');
x.mag_us = none;
x.mag_b = z(3);
x.mag_age = big;
x.baro_us = none;
x.baro_alt = z(1);                    % ISA pressure altitude of the last sample, m
x.baro_dt = z(1);                     % s between the last two baro samples
x.baro_age = big;
x.gps_us = none;
x.gps_dt = z(1);                      % s between the last two fixes
x.gps_age = big;

% Vertical (up positive): altitude above the start point, climb rate,
% vertical accel bias, baro offset (pressure altitude at the start point)
x.alt_ok = false;
x.h = z(1);
x.vh = z(1);
x.ab = z(1);
x.baro_off = z(1);

% Horizontal (N, E) and the ring buffer of past predictions for latency
% compensation: column mod(k, 256) + 1 holds [p_n; p_e; v_n; v_e] at step k.
x.hor_ok = false;
x.p_ne = z(2);
x.v_ne = z(2);
x.buf = zeros(4, 256, 'like', est.g);
x.buf_k = uint32(0);

% GPS acceleration reference (est_gps_accel_ref.m): INS velocity, its
% 10 ms history (128 ticks = 1.28 s: window + latency), the last 16 fix
% velocities and times, and the resulting tilt error in N with its age.
x.v_ins = z(3);
x.vins_buf = zeros(3, 128, 'like', est.g);
x.vins_k = uint32(0);
x.gv_hist = zeros(3, 16, 'like', est.g);
x.gt_hist = zeros(16, 1, 'uint64');
x.g_k = uint32(0);
x.e_gps_n = z(3);
x.e_gps_age = big;
x.a_gps_h = z(1);                     % horizontal acceleration over the window, from GPS

% Home
x.home_ok = false;
x.home_us = uint64(0);
x.home_lat = 0;                       % rad, double
x.home_lon = 0;                       % rad, double
x.home_alt = z(1);                    % m above the ellipsoid

% Uncertainty and landed detector
x.pos_std = est.pos_std_max*ones(3, 1, 'like', est.g);
x.og_timer = z(1);
end
