function [imu, x] = imu_step(t, truth, env, n_g, n_a, w_g, w_a, x, sp)
%IMU_STEP One IMU sample at the ODR (ICM-42688-P), plus the driver's decimation.
%   Called by sensor_models every 1/sp.imu.odr_hz. Truth is body frame at the
%   CG; the result is an ICD-001 ImuSample in body frame. Chain:
%     lever arm -> body to sensor frame -> scale/cross-axis, bias, bias walk,
%     white noise -> saturate (count clips) -> 16-bit quantize -> AAF
%     (2nd order) -> average sp.imu.decimation samples -> sensor to body.
%   n_g, n_a, w_g, w_a: unit Gaussian noise for white noise and bias walk.
%   x: state, carried by a Unit Delay in the model:
%     1:6 AAF z1, 7:12 AAF z2 (gyro xyz, accel xyz, sensor frame)
%     13:18 bias walk (sensor frame), 19:24 window sum, 25 window clips,
%     26 window count, 27:32 last output gyro_b/accel_b, 33 last clips,
%     34 AAF started, 35:37 last raw gyro (body), 38 last output time (s)
%#codegen
odr = sp.imu.odr_hz;
dt = 1/odr;

% Lever arm: specific force at the IMU, not at the CG.
r = sp.imu.pos_b;
w = truth.rate_b;
f = truth.specific_force_b + cross(truth.ang_accel_b, r) + cross(w, cross(w, r));

% Sensor frame, errors. White noise of density N sampled at the ODR has
% standard deviation N*sqrt(ODR), so its Allan deviation is N/sqrt(tau).
R_sb = sp.imu.R_b_s.';
g_s = sp.imu.gyro_M*(R_sb*w) + sp.imu.gyro_bias0 + x(13:15) ...
    + sp.imu.gyro_noise*sqrt(odr)*n_g;
a_s = sp.imu.accel_M*(R_sb*f) + sp.imu.accel_bias0 + x(16:18) ...
    + sp.imu.accel_noise*sqrt(odr)*n_a;
x(13:15) = x(13:15) + sp.imu.gyro_walk*sqrt(dt)*w_g;
x(16:18) = x(16:18) + sp.imu.accel_walk*sqrt(dt)*w_a;

[g_q, clip_g] = sat_quant(g_s, sp.imu.gyro_fs, sp.imu.gyro_lsb);
[a_q, clip_a] = sat_quant(a_s, sp.imu.accel_fs, sp.imu.accel_lsb);
u = [g_q; a_q];

% Anti-alias filter, direct form II transposed. The first sample starts it
% in steady state so a vehicle at rest does not see a startup transient.
y = u;
if sp.imu.aaf_enable
    b = sp.imu.aaf_b;
    a = sp.imu.aaf_a;
    if x(34) == 0
        x(1:6) = (1 - b(1))*u;
        x(7:12) = (b(3) - a(3))*u;
    end
    y = b(1)*u + x(1:6);
    x(1:6) = b(2)*u - a(2)*y + x(7:12);
    x(7:12) = b(3)*u - a(3)*y;
end
x(34) = 1;
x(35:37) = sp.imu.R_b_s*y(1:3);   % gyro_raw_b: latest sample at the ODR

% Driver decimation: average every sample since the last output. Outputs
% land on multiples of 1/out_hz; the first one (t = 0) is a single sample.
x(19:24) = x(19:24) + y;
x(25) = x(25) + double(clip_g || clip_a);
x(26) = x(26) + 1;
k = round(t*odr);
if mod(k, sp.imu.decimation) == 0
    m = x(19:24)/x(26);
    x(27:29) = sp.imu.R_b_s*m(1:3);
    x(30:32) = sp.imu.R_b_s*m(4:6);
    x(33) = x(25);
    x(38) = t - (x(26) - 1)/2*dt;   % midpoint of the window
    x(19:26) = 0;
end

imu.t_us = uint64(round(x(38)*1e6));
imu.gyro_b = single(x(27:29));
imu.accel_b = single(x(30:32));
imu.gyro_raw_b = single(x(35:37));
imu.temp_c = single(env.temp_k - 273.15 + sp.imu.temp_offset_c);
imu.clip_count = uint16(min(x(33), 65535));
imu.valid = true;
imu.instance = uint8(0);
end

function [v, clipped] = sat_quant(v, fs, lsb)
% Clip to the 16-bit range and round to the LSB. lsb = 0 (ideal) clips to
% +/-fs and skips rounding.
if lsb > 0
    lo = -32768*lsb;
    hi = 32767*lsb;
else
    lo = -fs;
    hi = fs;
end
clipped = any(v < lo | v > hi);
v = min(max(v, lo), hi);
if lsb > 0
    v = lsb*round(v/lsb);
end
end
