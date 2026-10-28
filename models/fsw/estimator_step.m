function [x, vs, home] = estimator_step(x, imu, mag, baro, gps, est)
%ESTIMATOR_STEP One 1 kHz step of the stage-1 estimator (complementary filters).
%   [x, vs, home] = estimator_step(x, imu, mag, baro, gps, est)
%   x     estimator state (estimator_state_init.m), returned updated
%   imu, mag, baro, gps   ICD-001 messages as last received (mag, baro and
%         gps are held between arrivals; a new one is detected by t_us
%         changing with valid set)
%   est   parameters (estimator_params.m)
%   vs    ICD-002 VehicleState for imu.t_us (computed in this same step)
%   home  ICD-002 HomePosition
%   Numeric outputs take the class of est.g: single in the model, double
%   when the numerics test runs this file in double.
%#codegen
dt = est.dt;
c = @(v) cast(v, 'like', dt);

%% New aiding samples
new_mag = mag.valid && mag.t_us ~= x.mag_us;
if new_mag
    x.mag_us = mag.t_us;
    x.mag_b = c(mag.field_b);
    x.mag_age = zeros('like', dt);
else
    x.mag_age = x.mag_age + dt;
end
new_baro = baro.valid && baro.t_us ~= x.baro_us;
if new_baro
    if x.baro_us ~= intmax('uint64')
        x.baro_dt = c(double(baro.t_us - x.baro_us)*1e-6);
    end
    x.baro_us = baro.t_us;
    x.baro_alt = baro_altitude(c(baro.pressure_pa), est);
    x.baro_age = zeros('like', dt);
else
    x.baro_age = x.baro_age + dt;
end
new_gps = gps.valid && gps.fix_type >= 3 && gps.t_us ~= x.gps_us;
if new_gps
    if x.gps_us ~= intmax('uint64')
        x.gps_dt = c(double(gps.t_us - x.gps_us)*1e-6);
    end
    x.gps_us = gps.t_us;
    x.gps_age = zeros('like', dt);
else
    x.gps_age = x.gps_age + dt;
end

%% Home: from the parameters, or from the first good 3D fix
if ~x.home_ok
    if est.home_source == 1
        x.home_ok = true;
        x.home_us = imu.t_us;
        x.home_lat = est.home_lat_rad;
        x.home_lon = est.home_lon_rad;
        x.home_alt = est.home_alt_m;
    elseif new_gps
        x.home_ok = true;
        x.home_us = gps.t_us;
        x.home_lat = gps.lat_rad;
        x.home_lon = gps.lon_rad;
        x.home_alt = c(gps.alt_m);
    end
end

%% Attitude
gyro = c(imu.gyro_b);
accel = c(imu.accel_b);
if imu.clip_count > 0
    x.clip_hold = est.clip_hold_s;
    x.boost = est.boost_s;
    x.att_std = x.att_std + est.att_std_clip;
else
    x.clip_hold = max(zeros('like', dt), x.clip_hold - dt);
end
if ~x.att_ok
    if imu.valid && x.mag_age < est.mag_timeout_s
        x.q = est_attitude_init(accel, x.mag_b, est);
        x.att_ok = true;
        x.att_std = 2*est.att_std_min;
    end
else
    x = est_attitude_update(x, gyro, accel, est);
end
R = quat_to_dcm(x.q);
accel_n = R*accel + [0; 0; est.g];

%% GPS acceleration reference (used by the next attitude steps)
x = est_gps_accel_ref(x, new_gps, c(gps.vel_n), gps.t_us, imu.t_us, accel_n, est);

%% Vertical and horizontal
x = est_vertical_update(x, -accel_n(3), new_baro, est);
gps_p = zeros(2, 1, 'like', dt);
gps_v = zeros(2, 1, 'like', dt);
delay_s = zeros('like', dt);
if new_gps && x.home_ok
    home_s = struct('lat_rad', x.home_lat, 'lon_rad', x.home_lon, ...
        'alt_m', double(x.home_alt));
    p = lla_to_ned(gps.lat_rad, gps.lon_rad, double(gps.alt_m), home_s);
    gps_p = c(p(1:2));
    gps_v = c(gps.vel_n(1:2));
    delay_s = c(double(imu.t_us - min(gps.t_us, imu.t_us))*1e-6);
end
x = est_horizontal_update(x, accel_n(1:2), new_gps && x.home_ok, gps_p, gps_v, delay_s, est);

%% Uncertainty, validity, landed detector
[x, flags] = est_status_update(x, gyro - x.bias, accel, new_gps, c(gps.h_acc_m), est);

%% Outputs
vs.t_us = imu.t_us;
vs.q_nb = x.q;
vs.rate_b = gyro - x.bias;
vs.ang_accel_b = zeros(3, 1, 'like', dt);   % optional (ICD-002); controllers differentiate rate_b
vs.accel_n = accel_n;
vs.vel_n = [x.v_ne; -x.vh];
vs.pos_n = [x.p_ne; -x.h];
vs.gyro_bias_b = x.bias;
vs.att_valid = flags.att_valid;
vs.vel_valid = flags.vel_valid;
vs.pos_valid = flags.pos_valid;
vs.alt_valid = flags.alt_valid;
vs.att_std_rad = x.att_std;
vs.pos_std_m = x.pos_std;
vs.on_ground = flags.on_ground;

home.t_us = x.home_us;
home.lat_rad = x.home_lat;
home.lon_rad = x.home_lon;
home.alt_m = x.home_alt;
home.valid = x.home_ok;
end
