function sp = sensor_params(varargin)
%SENSOR_PARAMS Default parameters for sensor_models.
%   sp = sensor_params() returns the struct the model reads as the base
%   workspace variable `sp`. Options (name-value):
%     'ideal'      false  true turns every error off (noise, bias, bias walk,
%                         scale/cross-axis, quantization, hard/soft iron, baro
%                         offsets, GPS position/velocity errors) and the IMU
%                         anti-alias filter, for debugging. Range limits and
%                         GPS latency stay: they are not errors.
%     'imu_odr_hz' 1000   IMU output data rate the chain runs at. 1000 is
%                         FW-1 Stage A (data-ready reads, no decimation, so
%                         gyro_raw_b = gyro_b); 8000 is Stage B (FIFO, 8:1
%                         decimation by averaging in the driver). 8000 needs
%                         a model step of 0.125 ms.
%   Random per-unit errors (turn-on bias, scale, cross-axis, iron) are drawn
%   once here from fixed seeds, so every run sees the same "unit".
%
%   Hardware (2026-10):
%     IMU   ICM-42688-P (Teyleten breakout). Numbers are "datasheet typical,
%           verify" unless marked "assumed".
%     Mag   QMC5883 on the Walksnail WS-M181 GPS module. L or P variant not
%           known yet; modeled as QMC5883L (+/-8 G range, 3000 LSB/G). Raw-ish
%           output with small residual hard/soft iron: calibration is M7.
%     Baro  Bosch BMP388 (ordered; I2C or SPI per the board pin plan).
%     GPS   Walksnail WS-M181 = u-blox M10, UBX NAV-PVT at 10 Hz (5 Hz option).
p = inputParser;
p.addParameter('ideal', false);
p.addParameter('imu_odr_hz', 1000);
p.parse(varargin{:});
ideal = p.Results.ideal;
g0 = 9.80665;
dps = pi/180;

%% Mounting (ICD-005 BOARD). Rotations map part axes into the parent frame.
sp.board.rot_b_brd = 'ROT_NONE';          % flight controller board -> body
sp.imu.rot = 'ROT_NONE';                  % IMU chip -> board
sp.mag.rot = 'ROT_NONE';                  % external mag (GPS mast) -> body

%% IMU: ICM-42688-P
sp.imu.odr_hz = p.Results.imu_odr_hz;
sp.imu.out_hz = 1000;                     % ImuSample rate (ICD-001)
sp.imu.decimation = sp.imu.odr_hz/sp.imu.out_hz;
assert(sp.imu.decimation >= 1 && mod(sp.imu.decimation, 1) == 0, ...
    'imu_odr_hz must be a multiple of 1000');
sp.imu.pos_b = [0; 0; 0];                 % m, IMU position relative to the CG (lever arm)
sp.imu.gyro_fs = 2000*dps;                % rad/s full scale
sp.imu.accel_fs = 16*g0;                  % m/s^2 full scale
sp.imu.gyro_lsb = sp.imu.gyro_fs/32768;   % 16-bit
sp.imu.accel_lsb = sp.imu.accel_fs/32768;
sp.imu.gyro_noise = 2.8e-3*dps;           % (rad/s)/sqrt(Hz), datasheet typical 2.8 mdps/rtHz
sp.imu.accel_noise = 70e-6*g0;            % (m/s^2)/sqrt(Hz), datasheet typical 70 ug/rtHz
sp.imu.gyro_walk = 2e-5;                  % (rad/s)/sqrt(s), assumed (not in datasheet)
sp.imu.accel_walk = 3e-4;                 % (m/s^2)/sqrt(s), assumed (not in datasheet)
% Anti-alias filter: on-chip AAF modeled as a 2nd-order Butterworth at the
% ODR (the chip's AAF is a 2nd-order filter; pick the bandwidth from its
% AAF table and verify). Its DC group delay is reported as aaf_delay_s.
sp.imu.aaf_enable = true;
sp.imu.aaf_hz = 258;                      % -3 dB, verify against the datasheet AAF table
sp.imu.temp_offset_c = 0;                 % die temperature above ambient, assumed
sp.imu.seed = struct('gyro_noise', 101, 'accel_noise', 102, ...
    'gyro_walk', 103, 'accel_walk', 104, 'unit', 105);
s = RandStream('mt19937ar', 'Seed', sp.imu.seed.unit);
sp.imu.gyro_bias0 = 0.5*dps*randn(s, 3, 1);         % turn-on residual bias, ~0.5 dps
sp.imu.accel_bias0 = 20e-3*g0*randn(s, 3, 1);       % ~20 mg
sp.imu.gyro_M = errMatrix(s, 0.005, 0.01);          % scale ~0.5%, cross-axis ~1%
sp.imu.accel_M = errMatrix(s, 0.005, 0.01);

%% Mag: QMC5883 (modeled as QMC5883L)
sp.mag.rate_hz = 100;
sp.mag.range_g = 8;                       % +/-8 G
sp.mag.lsb_g = 1/3000;                    % 3000 LSB/G at +/-8 G, verify
sp.mag.noise_g = 2e-3;                    % G rms per axis, ~2 mG
sp.mag.seed = struct('noise', 201, 'unit', 202);
s = RandStream('mt19937ar', 'Seed', sp.mag.seed.unit);
sp.mag.hard_iron_g = 5e-3*randn(s, 3, 1); % residual offset, sensor frame, ~5 mG
sp.mag.soft_iron = errMatrix(s, 0.02, 0.01);   % residual gain ~2%, cross ~1%

%% Baro: Bosch BMP388
% Drone setting: pressure x8 oversampling, temperature x1, IIR coefficient 2,
% 50 Hz ODR (the part does up to 200 Hz). RMS noise for that setting is
% assumed 1.4 Pa, about 12 cm of altitude; verify against the datasheet's
% noise table. The IIR lag is not modeled separately.
sp.baro.enabled = true;
sp.baro.rate_hz = 50;
sp.baro.noise_pa = 1.4;                   % Pa rms
sp.baro.tco_pa_per_k = 0.75;              % temperature coefficient of offset, Pa/K
sp.baro.t_ref_k = 298.15;                 % K, where the offset is zero
sp.baro.drift_pa = 8;                     % Pa, 1-sigma slow drift (relative accuracy +/-8 Pa)
sp.baro.drift_tau_s = 600;                % s, Gauss-Markov time constant, assumed
sp.baro.seed = struct('noise', 301, 'drift', 302);
s = RandStream('mt19937ar', 'Seed', 303);
sp.baro.drift0_pa = sp.baro.drift_pa*randn(s);

%% GPS: u-blox M10 (Walksnail WS-M181), NAV-PVT
sp.gps.rate_hz = 10;
sp.gps.latency_s = 0.1;                   % measurement time -> output
sp.gps.pos_sigma_m = [1.5/1.1774; 1.5/1.1774; 3];   % Gauss-Markov N, E, D (1.5 m CEP horizontal)
sp.gps.pos_tau_s = 60;
sp.gps.pos_white_m = 0.1;                 % per-axis white noise on top
sp.gps.vel_sigma_mps = 0.05;              % per axis
sp.gps.fix_type = 3;
sp.gps.num_sats = 12;
sp.gps.seed = struct('pos', 401, 'white', 402, 'vel', 403, 'unit', 404);
s = RandStream('mt19937ar', 'Seed', sp.gps.seed.unit);
sp.gps.pos_err0_m = sp.gps.pos_sigma_m.*randn(s, 3, 1);  % start on the stationary distribution

%% Ideal mode: every error off
if ideal
    sp.imu.gyro_noise = 0; sp.imu.accel_noise = 0;
    sp.imu.gyro_walk = 0; sp.imu.accel_walk = 0;
    sp.imu.gyro_bias0 = zeros(3, 1); sp.imu.accel_bias0 = zeros(3, 1);
    sp.imu.gyro_M = eye(3); sp.imu.accel_M = eye(3);
    sp.imu.gyro_lsb = 0; sp.imu.accel_lsb = 0;
    sp.imu.aaf_enable = false;
    sp.mag.noise_g = 0; sp.mag.lsb_g = 0;
    sp.mag.hard_iron_g = zeros(3, 1); sp.mag.soft_iron = eye(3);
    sp.baro.noise_pa = 0; sp.baro.tco_pa_per_k = 0;
    sp.baro.drift_pa = 0; sp.baro.drift0_pa = 0;
    sp.gps.pos_sigma_m = zeros(3, 1); sp.gps.pos_err0_m = zeros(3, 1);
    sp.gps.pos_white_m = 0; sp.gps.vel_sigma_mps = 0;
end
sp = sensor_params_derive(sp);
end

function M = errMatrix(s, scaleSigma, crossSigma)
% I + random scale error on the diagonal + random cross-axis terms.
M = eye(3) + diag(scaleSigma*randn(s, 3, 1));
off = ~eye(3);
M(off) = crossSigma*randn(s, 6, 1);
end
