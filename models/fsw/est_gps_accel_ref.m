function x = est_gps_accel_ref(x, new_gps, gps_vel_n, gps_t_us, imu_t_us, accel_n, est)
%EST_GPS_ACCEL_REF Tilt reference from GPS: compare velocity changes from GPS and IMU.
%   Under a sustained acceleration (turns, long pushes) the accelerometer
%   no longer points at gravity and |f| can stay close to g, so the norm
%   gating cannot catch it. Instead, on each new fix compare, over the last
%   est.acc_ref_window_s of fixes:
%     F_true = dv_gps - g*T             (what the specific force must have been)
%     F_meas = dv_ins - g*T = sum R*f*dt  (what the IMU says, rotated with the estimate)
%   Their directions differ by the tilt error; x.e_gps_n = F_meas^ x F_true^
%   (N frame) is used by est_attitude_update in place of the static gravity
%   reference while it is fresh. dv_ins comes from an INS velocity
%   (integral of accel_n, never corrected) stored every 10 ms for the last
%   1.28 s, looked up at the fix times (t_us), so GPS latency is handled.
%#codegen
dt = est.dt;
nb = size(x.vins_buf, 2);
nh = size(x.gv_hist, 2);
x.v_ins = x.v_ins + accel_n*dt;
x.vins_k = x.vins_k + 1;
if mod(x.vins_k, uint32(10)) == 0
    x.vins_buf(:, mod(double(x.vins_k/10), nb) + 1) = x.v_ins;
end
x.e_gps_age = x.e_gps_age + dt;
if ~new_gps
    return
end
x.g_k = x.g_k + 1;
x.gv_hist(:, mod(double(x.g_k), nh) + 1) = gps_vel_n;
x.gt_hist(mod(double(x.g_k), nh) + 1) = gps_t_us;
w = double(est.acc_ref_fixes);
if double(x.g_k) <= w
    return
end
t_j = x.gt_hist(mod(double(x.g_k) - w, nh) + 1);
v_j = x.gv_hist(:, mod(double(x.g_k) - w, nh) + 1);
tick = floor(double(x.vins_k)/10);              % newest stored 10 ms tick
back_k = round(double(imu_t_us - min(gps_t_us, imu_t_us))*1e-4);
back_j = round(double(imu_t_us - min(t_j, imu_t_us))*1e-4);
if back_j >= nb - 1
    return                                      % window older than the buffer
end
vins_k = x.vins_buf(:, mod(tick - back_k, nb) + 1);
vins_j = x.vins_buf(:, mod(tick - back_j, nb) + 1);
T = cast(double(gps_t_us - t_j)*1e-6, 'like', dt);
gT = [0; 0; est.g*T];
F_true = (gps_vel_n - v_j) - gT;
F_meas = (vins_k - vins_j) - gT;
x.e_gps_n = cross(F_meas/norm(F_meas), F_true/norm(F_true));
x.e_gps_age = zeros('like', dt);
x.a_gps_h = norm(gps_vel_n(1:2) - v_j(1:2))/T;
end
