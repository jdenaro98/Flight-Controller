function h = build_estimator_harness(folder)
%BUILD_ESTIMATOR_HARNESS TEST-ONLY closed-loop harness for fsw_estimator.
%   h = build_estimator_harness(folder) builds and saves
%   harness_estimator.slx in folder (a temporary folder in the tests) and
%   returns its name. Not part of the flight software.
%
%   plant_propulsion -> plant_6dof -> plant_environment (inlined subsystems,
%   ICD-006 wiring rule) -> sensor_models (inlined) -> rate transitions to
%   1 kHz -> fault injection -> fsw_estimator (Model block, the FSW under
%   test). A TEST-ONLY truth-feedback stabilizer (test_stabilizer_step.m)
%   reads plant_6dof's kin_state and flies scripted maneuvers.
%
%   External inputs: script (12, test_stabilizer_step.m) and faults (5:
%   [gps_off; mag_disturbance_b(3) in G; imu_clip]), both at 1 kHz.
%   Outputs (all logged at 1 kHz): vehicle_state, home_position, truth
%   (PlantTruth) and the estimator's inputs est_imu, est_mag, est_baro,
%   est_gps (as the estimator saw them, after the rate transitions and fault
%   injection: the back-to-back test vectors).
%   Variables it needs: veh, pp, envp, sp, est, est_x0, stab.
h = 'harness_estimator';
if bdIsLoaded(h)
    close_system(h, 0);
end
plantDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'plant');
sensDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'sensors');
load_system(fullfile(plantDir, 'plant_propulsion.slx'));
load_system(fullfile(plantDir, 'plant_6dof.slx'));
load_system(fullfile(plantDir, 'plant_environment.slx'));
load_system(fullfile(sensDir, 'sensor_models.slx'));

new_system(h);
set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.25e-3', ...
    'EnableMultiTasking', 'off', 'AlgebraicLoopMsg', 'error', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Dataset', ...
    'ReturnWorkspaceOutputs', 'on', 'LimitDataPoints', 'off');

% Plants and sensors: copies of the models' contents (no Model blocks, so
% feedthrough is checked per block and the loop closes through integrators).
addCopy(h, 'propulsion', 'plant_propulsion', [400 40 550 120]);
addCopy(h, 'body', 'plant_6dof', [650 40 800 200]);
addCopy(h, 'environment', 'plant_environment', [650 300 800 360]);
addCopy(h, 'sensors', 'sensor_models', [900 40 1050 200]);

% External inputs
add_block('simulink/Sources/In1', [h '/script'], 'Position', [30 63 60 77], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '12');
add_block('simulink/Sources/In1', [h '/faults'], 'Position', [30 463 60 477], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '5');
add_block('simulink/Sources/Digital Clock', [h '/clk'], 'Position', [30 20 60 40], ...
    'SampleTime', '1e-3');

% TEST-ONLY stabilizer on truth
fcn(h, 'TEST_ONLY_stabilizer', [150 20 300 120], {
    'function cmd = TEST_ONLY_stabilizer(t, kin, script, stab)'
    '% TEST-ONLY truth-feedback stabilizer (test_stabilizer_step.m). NOT FSW.'
    'cmd = test_stabilizer_step(t, kin, script, stab);'
    }, struct('kin', 'Bus: KinematicState', 'cmd', 'Bus: ActuatorCommand'), {'stab'});

% Rate transitions to the estimator's 1 kHz. Slow-to-fast without the
% deterministic delay: the estimator sees each sample from the step it is
% published, held until the next one.
names = {'imu', 'mag', 'baro', 'gps'};
for k = 1:4
    add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_' names{k}], ...
        'Position', [1120 30 + 50*k 1150 50 + 50*k], 'OutPortSampleTime', '1e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end

% TEST-ONLY fault injection
fcn(h, 'TEST_ONLY_faults', [1200 60 1350 280], {
    'function [imu_o, mag_o, baro_o, gps_o] = TEST_ONLY_faults(imu, mag, baro, gps, f)'
    '% TEST-ONLY fault injection between the sensors and the estimator.'
    '% f = [gps_off; mag_disturbance_b (G); imu_clip].'
    'imu_o = imu; mag_o = mag; baro_o = baro; gps_o = gps;'
    'if f(1) > 0.5'
    '    gps_o.valid = false;'
    '    gps_o.fix_type = uint8(0);'
    'end'
    'mag_o.field_b = mag.field_b + single(f(2:4));'
    'if f(5) > 0.5'
    '    % Spurious roll rate beyond full scale: the gyro reads +full scale.'
    '    imu_o.gyro_b(1) = single(32767*2000/32768*pi/180);'
    '    imu_o.clip_count = uint16(1);'
    'end'
    }, struct('imu', 'Bus: ImuSample', 'mag', 'Bus: MagSample', 'baro', 'Bus: BaroSample', ...
              'gps', 'Bus: GpsFix', 'imu_o', 'Bus: ImuSample', 'mag_o', 'Bus: MagSample', ...
              'baro_o', 'Bus: BaroSample', 'gps_o', 'Bus: GpsFix'), {});

% The flight software under test
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_estimator'], ...
    'ModelName', 'fsw_estimator', 'Position', [1450 60 1600 280]);

% Outputs, all logged at 1 kHz
outs = {'vehicle_state', 'VehicleState'; 'home_position', 'HomePosition'
        'truth', 'PlantTruth'; 'est_imu', 'ImuSample'; 'est_mag', 'MagSample'
        'est_baro', 'BaroSample'; 'est_gps', 'GpsFix'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [h '/' outs{k, 1}], ...
        'Position', [1700 40 + 50*k 1730 54 + 50*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}], 'SampleTime', '1e-3');
end
add_block('simulink/Sinks/Terminator', [h '/term_motor'], 'Position', [650 220 670 240]);
add_block('simulink/Sinks/Terminator', [h '/term_vstate'], 'Position', [900 250 920 270]);
add_block('simulink/Sinks/Terminator', [h '/term_euler'], 'Position', [900 280 920 300]);
add_block('simulink/Sinks/Terminator', [h '/term_turb'], 'Position', [900 330 920 350]);

% Wiring: [source, destination, signal name]
w = {'clk/1', 'TEST_ONLY_stabilizer/1', 't'
     'body/4', 'TEST_ONLY_stabilizer/2', 'kin_state'
     'script/1', 'TEST_ONLY_stabilizer/3', 'script'
     'TEST_ONLY_stabilizer/1', 'propulsion/1', 'actuator_cmd'
     'environment/1', 'propulsion/2', 'env'
     'environment/1', 'body/2', 'env'
     'environment/1', 'sensors/2', 'env'
     'environment/2', 'term_turb/1', 'turb_b'
     'propulsion/1', 'body/1', 'wrench'
     'propulsion/2', 'term_motor/1', 'motor_state'
     'body/1', 'term_vstate/1', 'vehicle_state_truth'
     'body/2', 'sensors/1', 'plant_truth'
     'body/2', 'truth/1', 'plant_truth'
     'body/3', 'term_euler/1', 'euler_deg'
     'body/4', 'environment/1', 'kin_state'
     'sensors/1', 'rt_imu/1', 'imu_raw'
     'sensors/2', 'rt_mag/1', 'mag_raw'
     'sensors/3', 'rt_baro/1', 'baro_raw'
     'sensors/4', 'rt_gps/1', 'gps_raw'
     'rt_imu/1', 'TEST_ONLY_faults/1', 'imu_1k'
     'rt_mag/1', 'TEST_ONLY_faults/2', 'mag_1k'
     'rt_baro/1', 'TEST_ONLY_faults/3', 'baro_1k'
     'rt_gps/1', 'TEST_ONLY_faults/4', 'gps_1k'
     'faults/1', 'TEST_ONLY_faults/5', 'faults'
     'TEST_ONLY_faults/1', 'fsw_estimator/1', 'est_imu'
     'TEST_ONLY_faults/2', 'fsw_estimator/2', 'est_mag'
     'TEST_ONLY_faults/3', 'fsw_estimator/3', 'est_baro'
     'TEST_ONLY_faults/4', 'fsw_estimator/4', 'est_gps'
     'TEST_ONLY_faults/1', 'est_imu/1', 'est_imu'
     'TEST_ONLY_faults/2', 'est_mag/1', 'est_mag'
     'TEST_ONLY_faults/3', 'est_baro/1', 'est_baro'
     'TEST_ONLY_faults/4', 'est_gps/1', 'est_gps'
     'fsw_estimator/1', 'vehicle_state/1', 'vehicle_state'
     'fsw_estimator/2', 'home_position/1', 'home_position'};
for k = 1:size(w, 1)
    l = add_line(h, w{k, 1}, w{k, 2}, 'autorouting', 'smart');
    set_param(l, 'Name', w{k, 3});
end
save_system(h, fullfile(folder, [h '.slx']));
end

function addCopy(h, name, mdl, pos)
% Subsystem holding a copy of model mdl's contents (same ports, same order).
blk = [h '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', blk, 'Position', pos);
Simulink.SubSystem.deleteContents(blk);
Simulink.BlockDiagram.copyContentsToSubsystem(mdl, blk);
end

function fcn(h, name, pos, code, types, params)
blk = [h '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(code, newline);
chart.SampleTime = '1e-3';
for k = fieldnames(types).'
    d = chart.find('-isa', 'Stateflow.Data', 'Name', k{1});
    d.DataType = types.(k{1});
end
for k = 1:numel(params)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
end
