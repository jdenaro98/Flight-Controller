function est = estimator_params()
%ESTIMATOR_PARAMS Tunable parameters for fsw_estimator (ICD-005 group `est`).
%   est = estimator_params() returns the struct the model reads as the base
%   workspace variable `est`. Everything is single (flight core), except the
%   home latitude/longitude, which are double as in ICD-002. Names here are
%   the ICD-005 `est.*` names.
%
%   Stage 1 estimator: complementary filters, no EKF.
%     Attitude: Mahony filter with gyro bias integral, accel correction
%       down-weighted when |accel| is away from g, heading-only mag correction
%       gated on field norm and dip.
%     Vertical: baro + accel, 3rd order (altitude, climb rate, accel bias),
%       baro offset trimmed slowly to GPS altitude.
%     Horizontal: GPS + accel, 2nd order, with GPS latency compensation from
%       a ring buffer of past predictions.
s = @single;
envp = environment_params();

%% Attitude (Mahony)
est.kp_acc = s(1.0);                  % rad/s per unit error: tilt correction gain (tau ~1 s)
est.kp_mag = s(1.0);                  % rad/s per unit error: heading correction gain
est.ki = s(0.05);                     % 1/s: gyro bias integral gain
est.ki_err_max = s(0.05);             % rad: integrate bias only while |error| is below this (anti-windup)
est.bias_max = s(0.1);                % rad/s, clamp on the bias estimate
est.acc_gps_comp = true;              % tilt reference from GPS vs IMU velocity change (est_gps_accel_ref.m)
est.acc_ref_fixes = uint8(10);        % window, in fixes (1 s at 10 Hz; longer = less GPS velocity noise)
est.acc_ref_max_age_s = s(0.3);       % fall back to gravity if no fresh GPS reference
est.acc_ref_min_mps2 = s(0.5);        % use the GPS reference only above this horizontal acceleration
est.acc_gating = true;                % fallback: down-weight accel when |f| is away from g
est.acc_gate = s(0.15);               % accel weight is 0 when | |f| - g | >= acc_gate*g
est.acc_err_gating = true;            % fallback: down-weight accel when its tilt error is large
est.acc_err_lo = s(deg2rad(2));       % rad, full weight below this gravity-reference error
est.acc_err_hi = s(deg2rad(5));       % rad, zero weight above (0.34 to 0.86 m/s^2 sideways)
est.acc_err_hold_s = s(0.5);            % s, a large error lasting this long is corrected anyway
est.mag_ref_n = s(envp.mag_n);        % G, expected field at home (WMM, same as the sim)
est.mag_norm_gate = s(0.15);          % reject mag if | |m| - |ref| | > gate*|ref|
est.mag_dip_gate = s(deg2rad(10));    % reject mag if its dip differs from ref by more
est.boost_kp = s(5);                  % rad/s, tilt gain after an IMU clip (recovery)
est.boost_s = s(2);                   % s, how long the boost lasts
est.clip_hold_s = s(1);               % s, att_valid stays false this long after a clip

%% Vertical (baro + accel)
est.alt_omega = s(1.5);               % rad/s, complementary filter bandwidth
est.baro_gps_tau = s(60);             % s, time constant for trimming the baro offset to GPS
est.alt_init_wait_s = s(1);           % s, wait this long for GPS before assuming "on the ground at home"

%% Horizontal (GPS + accel)
est.hor_tau_p = s(1.0);               % s, position correction time constant
est.hor_tau_v = s(0.5);               % s, velocity correction time constant
est.gps_delay_comp = true;            % correct the state at the fix time, not now
est.gps_max_delay_s = s(0.25);        % s, older fixes are applied without compensation

%% Timeouts (flags drop before the estimate is unusable)
est.mag_timeout_s = s(0.5);
est.baro_timeout_s = s(0.5);
est.gps_vel_timeout_s = s(1.0);       % vel_valid
est.gps_pos_timeout_s = s(2.0);       % pos_valid

%% Uncertainty heuristics (documented in ICD-002)
est.att_std_min = s(deg2rad(0.5));    % rad, floor with accel aiding
est.att_std_growth = s(deg2rad(0.3)); % rad/s, growth without accel aiding
est.att_std_tau = s(2);               % s, shrink time constant with aiding
est.att_std_max = s(deg2rad(10));     % rad, att_valid needs att_std below this
est.att_std_clip = s(deg2rad(5));     % rad, added on an IMU clip
est.pos_std_acc = s(0.3);             % m/s^2, assumed acceleration error when dead reckoning
est.pos_std_max = s(10);              % m, pos_valid needs pos_std below this
est.alt_std = s(0.3);                 % m, baro-aided altitude 1-sigma
est.alt_std_growth = s(0.5);          % m/s, without baro

%% Landed detector (placeholder until mode logic has throttle)
est.og_acc_tol = s(0.5);              % m/s^2, | |f| - g |
est.og_rate_tol = s(0.1);             % rad/s
est.og_vz_tol = s(0.3);               % m/s
est.og_alt_tol = s(2.0);              % m above the start point (baro drifts ~0.7 m)
est.og_time_s = s(1.0);               % s all conditions must hold

%% Home (HomePosition)
% home_source 1: the parameters below (sim default, so N matches the plant).
% home_source 0: the first good 3D GPS fix (target default once arming exists).
est.home_source = uint8(1);
est.home_lat_rad = envp.home.lat_rad; % double, as in ICD-002
est.home_lon_rad = envp.home.lon_rad; % double
est.home_alt_m = s(envp.home.alt_m);  % m above the WGS-84 ellipsoid

%% Constants
est.dt = s(1e-3);                     % s, base rate 1 kHz
est.g = s(9.80665);
est.isa_T0 = s(288.15);
est.isa_P0 = s(101325);
est.isa_lapse = s(0.0065);
est.isa_R = s(287.05287);
end
