%BUILD_SENSOR_MODELS Build sensor_models.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   PlantTruth + EnvState (continuous plant) -> ICD-001 ImuSample (1 kHz),
%   MagSample (100 Hz), BaroSample (50 Hz), GpsFix (10 Hz), exactly as the
%   drivers will deliver them: body frame, SI, single precision.
%   The model is discrete and multi-rate. Each sensor is one MATLAB Function
%   block calling its *_step.m (algebra only); sensor states live in visible
%   Unit Delay blocks, and every noise source is its own Random Number block
%   with its own seed.

mdl = 'sensor_models';
sensDir = fileparts(mfilename('fullpath'));
addpath(fileparts(sensDir));
setup_model_paths();

define_buses();
assignin('base', 'sp', sensor_params());
assignin('base', 'envp', environment_params());

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
mdlFile = fullfile(sensDir, [mdl '.slx']);
if isfile(mdlFile)
    delete(mdlFile);
end

new_system(mdl);
load_system(mdl);

%% Solver, logging and callbacks
% Same fixed step as the plant. With sp.imu.odr_hz = 8000 the step must be
% 0.125 ms (set FixedStep when simulating).
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', '0.25e-3', ...
    'StopTime', '10', ...
    'SaveTime', 'on', ...
    'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', ...
    'SaveFormat', 'Dataset', ...
    'SignalLogging', 'on', ...
    'SignalLoggingName', 'logsout', ...
    'LimitDataPoints', 'off', ...
    'ReturnWorkspaceOutputs', 'on');

% The model needs models/ on the path, the bus objects, `sp` (sensors) and
% `envp` (home location for GPS) in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'addpath(fileparts(fileparts(get_param(''sensor_models'', ''FileName''))));'
    'setup_model_paths();'
    'define_buses();'
    'sp = sensor_params();'
    'envp = environment_params();'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''ImuSample'', ''var''), define_buses(); end'
    'if ~exist(''sp'', ''var''), sp = sensor_params(); end'
    'if ~exist(''envp'', ''var''), envp = environment_params(); end'
    }, newline));

%% Root inports (continuous truth from the plant)
add_block('simulink/Sources/In1', [mdl '/plant_truth'], ...
    'Position', [30 213 60 227], 'OutDataTypeStr', 'Bus: PlantTruth');
add_block('simulink/Sources/In1', [mdl '/env'], ...
    'Position', [30 413 60 427], 'OutDataTypeStr', 'Bus: EnvState');

%% IMU at the ODR, then 1 kHz
ts = '1/sp.imu.odr_hz';
add_block('simulink/Sources/Digital Clock', [mdl '/clk_imu'], ...
    'Position', [150 20 190 40], 'SampleTime', ts);
noise(mdl, 'imu_gyro_noise', 'sp.imu.seed.gyro_noise', ts, [150 60 190 80]);
noise(mdl, 'imu_accel_noise', 'sp.imu.seed.accel_noise', ts, [150 90 190 110]);
noise(mdl, 'imu_gyro_walk', 'sp.imu.seed.gyro_walk', ts, [150 120 190 140]);
noise(mdl, 'imu_accel_walk', 'sp.imu.seed.accel_walk', ts, [150 150 190 170]);
add_block('simulink/Discrete/Unit Delay', [mdl '/imu_state'], ...
    'Position', [250 180 290 210], 'InitialCondition', 'zeros(38, 1)', ...
    'SampleTime', ts);
addFcn(mdl, 'imu', [350 20 520 210], ts, {
    'function [imu, x_next] = imu(t, truth, env, n_g, n_a, w_g, w_a, x, sp)'
    '% ICM-42688-P chain at the ODR and the driver''s decimation (imu_step.m).'
    '[imu, x_next] = imu_step(t, truth, env, n_g, n_a, w_g, w_a, x, sp);'
    }, struct('truth', 'Bus: PlantTruth', 'env', 'Bus: EnvState', ...
              'imu', 'Bus: ImuSample'));
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/imu_to_1khz'], ...
    'Position', [600 40 640 80], 'OutPortSampleTime', '1/sp.imu.out_hz');

%% Mag
ts = '1/sp.mag.rate_hz';
add_block('simulink/Sources/Digital Clock', [mdl '/clk_mag'], ...
    'Position', [150 250 190 270], 'SampleTime', ts);
noise(mdl, 'mag_noise', 'sp.mag.seed.noise', ts, [150 290 190 310]);
addFcn(mdl, 'mag', [350 250 520 330], ts, {
    'function mag = mag(t, truth, env, n, sp)'
    '% QMC5883 on the GPS mast (mag_step.m).'
    'mag = mag_step(t, truth, env, n, sp);'
    }, struct('truth', 'Bus: PlantTruth', 'env', 'Bus: EnvState', ...
              'mag', 'Bus: MagSample'));

%% Baro
ts = '1/sp.baro.rate_hz';
add_block('simulink/Sources/Digital Clock', [mdl '/clk_baro'], ...
    'Position', [150 370 190 390], 'SampleTime', ts);
noise(mdl, 'baro_noise', 'sp.baro.seed.noise', ts, [150 410 190 430], 1);
noise(mdl, 'baro_drift', 'sp.baro.seed.drift', ts, [150 440 190 460], 1);
add_block('simulink/Discrete/Unit Delay', [mdl '/baro_state'], ...
    'Position', [250 470 290 500], 'InitialCondition', 'sp.baro.drift0_pa', ...
    'SampleTime', ts);
addFcn(mdl, 'baro', [350 370 520 500], ts, {
    'function [baro, drift_next] = baro(t, env, n_noise, n_drift, drift, sp)'
    '% BMP388 (baro_step.m).'
    '[baro, drift_next] = baro_step(t, env, n_noise, n_drift, drift, sp);'
    }, struct('env', 'Bus: EnvState', 'baro', 'Bus: BaroSample'));

%% GPS: truth delayed by the receiver latency, then sampled
ts = '1/sp.gps.rate_hz';
add_block('simulink/Signal Routing/Bus Selector', [mdl '/truth_pos_vel'], ...
    'Position', [100 560 105 620]);
set_param([mdl '/truth_pos_vel'], 'OutputSignals', 'pos_n,vel_n');
add_block('simulink/Continuous/Transport Delay', [mdl '/gps_pos_delay'], ...
    'Position', [150 545 190 575], 'DelayTime', 'sp.gps.latency_s', ...
    'InitialOutput', '0', 'BufferSize', '8192');
add_block('simulink/Continuous/Transport Delay', [mdl '/gps_vel_delay'], ...
    'Position', [150 595 190 625], 'DelayTime', 'sp.gps.latency_s', ...
    'InitialOutput', '0', 'BufferSize', '8192');
add_block('simulink/Sources/Digital Clock', [mdl '/clk_gps'], ...
    'Position', [150 520 190 540], 'SampleTime', ts);
noise(mdl, 'gps_pos_noise', 'sp.gps.seed.pos', ts, [150 640 190 660]);
noise(mdl, 'gps_white_noise', 'sp.gps.seed.white', ts, [150 670 190 690]);
noise(mdl, 'gps_vel_noise', 'sp.gps.seed.vel', ts, [150 700 190 720]);
add_block('simulink/Discrete/Unit Delay', [mdl '/gps_state'], ...
    'Position', [250 730 290 760], 'InitialCondition', 'sp.gps.pos_err0_m', ...
    'SampleTime', ts);
addFcn(mdl, 'gps', [350 520 520 760], ts, {
    'function [gps, e_next] = gps(t, pos_d, vel_d, n_pos, n_white, n_vel, e, sp, envp)'
    '% u-blox M10 NAV-PVT about home (gps_step.m).'
    '[gps, e_next] = gps_step(t, pos_d, vel_d, n_pos, n_white, n_vel, e, sp, envp.home);'
    }, struct('gps', 'Bus: GpsFix'));

%% Root outports
% Each outport runs (and logs) at its message rate.
add_block('simulink/Sinks/Out1', [mdl '/imu_out'], 'Position', [720 53 750 67], ...
    'OutDataTypeStr', 'Bus: ImuSample', 'SampleTime', '1/sp.imu.out_hz');
add_block('simulink/Sinks/Out1', [mdl '/mag_out'], 'Position', [720 283 750 297], ...
    'OutDataTypeStr', 'Bus: MagSample', 'SampleTime', '1/sp.mag.rate_hz');
add_block('simulink/Sinks/Out1', [mdl '/baro_out'], 'Position', [720 403 750 417], ...
    'OutDataTypeStr', 'Bus: BaroSample', 'SampleTime', '1/sp.baro.rate_hz');
add_block('simulink/Sinks/Out1', [mdl '/gps_out'], 'Position', [720 583 750 597], ...
    'OutDataTypeStr', 'Bus: GpsFix', 'SampleTime', '1/sp.gps.rate_hz');

%% Wiring
wire(mdl, 'plant_truth/1', {'imu/2', 'mag/2', 'truth_pos_vel/1'}, 'plant_truth');
wire(mdl, 'env/1', {'imu/3', 'mag/3', 'baro/2'}, 'env');

wire(mdl, 'clk_imu/1', {'imu/1'}, 't_imu');
wire(mdl, 'imu_gyro_noise/1', {'imu/4'}, 'n_gyro');
wire(mdl, 'imu_accel_noise/1', {'imu/5'}, 'n_accel');
wire(mdl, 'imu_gyro_walk/1', {'imu/6'}, 'w_gyro');
wire(mdl, 'imu_accel_walk/1', {'imu/7'}, 'w_accel');
wire(mdl, 'imu_state/1', {'imu/8'}, 'x_imu');
wire(mdl, 'imu/2', {'imu_state/1'}, 'x_imu_next');
wire(mdl, 'imu/1', {'imu_to_1khz/1'}, 'imu_odr');
wire(mdl, 'imu_to_1khz/1', {'imu_out/1'}, 'imu');

wire(mdl, 'clk_mag/1', {'mag/1'}, 't_mag');
wire(mdl, 'mag_noise/1', {'mag/4'}, 'n_mag');
wire(mdl, 'mag/1', {'mag_out/1'}, 'mag');

wire(mdl, 'clk_baro/1', {'baro/1'}, 't_baro');
wire(mdl, 'baro_noise/1', {'baro/3'}, 'n_baro');
wire(mdl, 'baro_drift/1', {'baro/4'}, 'n_baro_drift');
wire(mdl, 'baro_state/1', {'baro/5'}, 'baro_drift');
wire(mdl, 'baro/2', {'baro_state/1'}, 'baro_drift_next');
wire(mdl, 'baro/1', {'baro_out/1'}, 'baro');

% Bus Selector outputs already carry the element names (pos_n, vel_n).
add_line(mdl, 'truth_pos_vel/1', 'gps_pos_delay/1', 'autorouting', 'smart');
add_line(mdl, 'truth_pos_vel/2', 'gps_vel_delay/1', 'autorouting', 'smart');
wire(mdl, 'clk_gps/1', {'gps/1'}, 't_gps');
wire(mdl, 'gps_pos_delay/1', {'gps/2'}, 'pos_n_delayed');
wire(mdl, 'gps_vel_delay/1', {'gps/3'}, 'vel_n_delayed');
wire(mdl, 'gps_pos_noise/1', {'gps/4'}, 'n_gps_pos');
wire(mdl, 'gps_white_noise/1', {'gps/5'}, 'n_gps_white');
wire(mdl, 'gps_vel_noise/1', {'gps/6'}, 'n_gps_vel');
wire(mdl, 'gps_state/1', {'gps/7'}, 'gps_err');
wire(mdl, 'gps/2', {'gps_state/1'}, 'gps_err_next');
wire(mdl, 'gps/1', {'gps_out/1'}, 'gps');

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'sensor_models: truth -> ICD-001 sensor messages (generated by build_sensor_models.m; edit the script, not the diagram)'
    'IMU ICM-42688-P at sp.imu.odr_hz (1 kHz Stage A / 8 kHz Stage B) -> 1 kHz ImuSample. Mag QMC5883 100 Hz. Baro BMP388 50 Hz. GPS u-blox M10 10 Hz, 100 ms latency.'
    'Logic: imu_step.m, mag_step.m, baro_step.m, gps_step.m. States: *_state Unit Delays. Noise: one Random Number block per source, seeds in sp.'
    'Parameters: sp (sensor_params.m; ideal mode turns every error off), envp (home). Buses: models/common/define_buses.m.'
    }, newline));
note.Position = [30 800 950 880];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s\n', mdlFile);

%% Local functions
function addFcn(mdl, name, pos, sampleTime, codeLines, dataTypes)
% Add a MATLAB Function block running at sampleTime, set its code, make `sp`
% and `envp` parameters (not ports), and set the listed bus types.
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(codeLines, newline);
chart.SampleTime = sampleTime;
for p = {'sp', 'envp'}
    d = chart.find('-isa', 'Stateflow.Data', 'Name', p{1});
    if ~isempty(d)
        d.Scope = 'Parameter';
    end
end
names = fieldnames(dataTypes);
for k = 1:numel(names)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', names{k});
    d.DataType = dataTypes.(names{k});
end
end

function noise(mdl, name, seed, sampleTime, pos, n)
% Unit-variance Gaussian noise, n channels (default 3) with seeds seed, seed+1, ...
if nargin < 6
    n = 3;
end
add_block('simulink/Sources/Random Number', [mdl '/' name], 'Position', pos, ...
    'Mean', sprintf('zeros(%d, 1)', n), 'Variance', sprintf('ones(%d, 1)', n), ...
    'Seed', sprintf('%s + (0:%d)''', seed, n - 1), 'SampleTime', sampleTime);
end

function wire(mdl, src, dsts, signalName)
% Draw one line per destination from the same source port, then name it.
for k = 1:numel(dsts)
    h = add_line(mdl, src, dsts{k}, 'autorouting', 'smart');
end
set_param(h, 'Name', signalName);
end
