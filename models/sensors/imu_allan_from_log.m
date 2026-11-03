function r = imu_allan_from_log(run_dir, varargin)
%IMU_ALLAN_FROM_LOG Allan deviation of a static fc-link IMU log (FW-1 item 7).
%   r = imu_allan_from_log(run_dir) reads <run_dir>/imu.csv (tools/fc-link,
%   one row per ImuSample) from a recording with the board sitting still,
%   computes the overlapping Allan deviation of gyro_b and accel_b on each
%   axis, reads the noise terms off it and prints them next to the values in
%   sensor_params() that sensor_models uses.
%
%   Options (name-value):
%     'plot'   true    log-log ADEV plot, gyro and accel, with the fitted lines
%     'skip_s' 2       seconds dropped from the start (bias estimation window,
%                      published with valid = 0 anyway)
%
%   r.tau_s, r.gyro_adev (rad/s), r.accel_adev (m/s^2): ADEV curves, one
%   column per axis. Noise terms, 1x3 each:
%     r.gyro_N   (rad/s)/sqrt(Hz)   angle random walk: ADEV at tau = 1 s
%                                   (warns if the slope there isn't ~-1/2)
%     r.gyro_B   rad/s              bias instability: ADEV minimum / 0.664
%     r.gyro_K   (rad/s)/sqrt(s)    rate random walk: ADEV on the +1/2 slope
%                                   line at tau = 3 s
%     r.accel_N, r.accel_B, r.accel_K: the same for accel (velocity random
%                                   walk, bias instability, acceleration RW)
%   r.fs_hz: sample rate from the t_us steps (the ICM clock, ~978 Hz).
%
%   The ADEV is computed here (no toolbox needed). The walk term is fit on
%   tau >= 1 s where the local slope is close to +1/2. Desk or building
%   vibration shows up as a hump at short tau and as bursts on the gyro;
%   record on a solid surface with nobody walking nearby. A 10-minute log
%   reaches tau ~ 60 s with useful
%   confidence, so K is only an estimate: if no +1/2 region is found, K is
%   NaN and the value in sensor_params stays the assumed one.
%
%   Example:
%     addpath('models'); setup_model_paths();
%     r = imu_allan_from_log('tools/fc-link/logs/run-1793681306');

p = inputParser;
p.addParameter('plot', true);
p.addParameter('skip_s', 2);
p.parse(varargin{:});

T = readtable(fullfile(run_dir, 'imu.csv'));
T = T(T.valid == 1, :);
t = double(T.t_us)*1e-6;
keep = t >= t(1) + p.Results.skip_s;
T = T(keep, :);
t = t(keep);

dt = diff(t);
dt0 = median(dt);
gaps = sum(dt > 1.5*dt0);
if gaps > 0
    warning('imu_allan_from_log:gaps', ...
        '%d gaps in t_us; ADEV assumes evenly spaced samples', gaps);
end
r.fs_hz = 1/dt0;
r.duration_s = t(end) - t(1);
r.n = height(T);

gyro = [T.gyro_b_x T.gyro_b_y T.gyro_b_z];
accel = [T.accel_b_x T.accel_b_y T.accel_b_z];

[r.tau_s, r.gyro_adev] = adev(gyro, dt0);
[~, r.accel_adev] = adev(accel, dt0);
[r.gyro_N, r.gyro_B, r.gyro_K] = noise_terms(r.tau_s, r.gyro_adev);
[r.accel_N, r.accel_B, r.accel_K] = noise_terms(r.tau_s, r.accel_adev);
r.gyro_std = std(gyro);
r.accel_std = std(accel);
r.accel_mean = mean(accel);
r.temp_c = [min(T.temp_c) mean(T.temp_c) max(T.temp_c)];

report(r);
if p.Results.plot
    plot_adev(r);
end
end

function [tau, sigma] = adev(x, dt)
% Overlapping Allan deviation, octave-spaced cluster sizes, each column.
n = size(x, 1);
theta = [zeros(1, size(x, 2)); cumsum(x, 1)*dt];  % integrated signal
m = unique(round(logspace(0, log10(floor((n - 1)/9)), 60)));  % >= 9 clusters
tau = m(:)*dt;
sigma = zeros(numel(m), size(x, 2));
for i = 1:numel(m)
    k = m(i);
    d = theta(1 + 2*k:end, :) - 2*theta(1 + k:end - k, :) + theta(1:end - 2*k, :);
    sigma(i, :) = sqrt(sum(d.^2, 1)/(2*(k*dt)^2*size(d, 1)));
end
end

function [N, B, K] = noise_terms(tau, sigma)
% Read the IEEE 952 terms off the ADEV curves, per column.
na = size(sigma, 2);
[N, B, K] = deal(nan(1, na));
lt = log10(tau);
for a = 1:na
    ls = log10(sigma(:, a));
    slope = gradient(ls, lt);
    % sigma = N/sqrt(tau), so N is the ADEV at tau = 1 s. Read it there
    % (log-log interpolation) rather than fitting every -1/2-slope point:
    % vibration puts a hump at tau ~ 0.01-0.1 s whose falling side also has
    % slope -1/2 and would bias a fit high (bench log 2026-11-03, gyro z).
    N(a) = 10^interp1(lt, ls, 0, 'linear');
    s1 = interp1(lt, slope, 0, 'linear');
    if abs(s1 + 0.5) > 0.15
        warning('imu_allan_from_log:slope', ...
            'axis %d: ADEV slope at tau = 1 s is %.2f, not -1/2; N is approximate', a, s1);
    end
    B(a) = min(sigma(:, a))/0.664;
    rw = abs(slope - 0.5) < 0.15 & tau >= 1;  % rate random walk region
    if any(rw)
        % sigma = K*sqrt(tau/3)
        K(a) = 10^mean(ls(rw) - 0.5*lt(rw) + 0.5*log10(3));
    end
end
end

function report(r)
dps = pi/180;
g0 = 9.80665;
sp = sensor_params();
fprintf('\nIMU static log: %d samples, %.1f s, %.2f Hz, temp %.2f..%.2f C\n', ...
    r.n, r.duration_s, r.fs_hz, r.temp_c(1), r.temp_c(3));
fprintf('accel mean [%.4f %.4f %.4f] m/s^2, |a| %.4f\n', r.accel_mean, norm(r.accel_mean));
fprintf('\n%-34s %10s %10s %10s %12s\n', '', 'x', 'y', 'z', 'model (sp)');
row = @(name, v, s, model) fprintf('%-34s %10.3g %10.3g %10.3g %12.3g\n', name, v/s, model/s);
row('gyro std (mdps)', r.gyro_std*1e3, dps, NaN);
row('gyro ARW N (mdps/rtHz)', r.gyro_N*1e3, dps, sp.imu.gyro_noise*1e3);
row('gyro bias instability (dps/h)', r.gyro_B*3600, dps, NaN);
row('gyro RRW K ((rad/s)/rts)', r.gyro_K, 1, sp.imu.gyro_walk);
row('accel std (mg)', r.accel_std*1e3, g0, NaN);
row('accel VRW N (ug/rtHz)', r.accel_N*1e6, g0, sp.imu.accel_noise*1e6);
row('accel bias instability (ug)', r.accel_B*1e6, g0, NaN);
row('accel RW K ((m/s^2)/rts)', r.accel_K, 1, sp.imu.accel_walk);
fprintf(['\nN feeds sp.imu.gyro_noise / accel_noise, K feeds gyro_walk / ' ...
    'accel_walk (sensor_params.m). The 8:1 average in the driver doesn''t ' ...
    'change N: ADEV at tau = 1 s is the same whatever the sample rate.\n\n']);
end

function plot_adev(r)
figure('Name', 'IMU Allan deviation');
names = {'x', 'y', 'z'};
subplot(1, 2, 1);
loglog(r.tau_s, r.gyro_adev*180/pi*3600, 'LineWidth', 1.2); hold on;
for a = 1:3
    if ~isnan(r.gyro_N(a))
        loglog(r.tau_s, r.gyro_N(a)./sqrt(r.tau_s)*180/pi*3600, ':', 'Color', [0.5 0.5 0.5]);
    end
end
grid on; xlabel('\tau (s)'); ylabel('ADEV (deg/h)'); title('gyro_b');
legend(names, 'Location', 'best');
subplot(1, 2, 2);
loglog(r.tau_s, r.accel_adev/9.80665*1e6, 'LineWidth', 1.2); hold on;
for a = 1:3
    if ~isnan(r.accel_N(a))
        loglog(r.tau_s, r.accel_N(a)./sqrt(r.tau_s)/9.80665*1e6, ':', 'Color', [0.5 0.5 0.5]);
    end
end
grid on; xlabel('\tau (s)'); ylabel('ADEV (\mug)'); title('accel_b');
legend(names, 'Location', 'best');
end
