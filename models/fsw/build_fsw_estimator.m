%BUILD_FSW_ESTIMATOR Build fsw_estimator.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   First flight-software model. Rules (differ from the plant models):
%   discrete 1 kHz, single precision (lat/lon double where ICD-002 says so),
%   no dynamic memory, no persistent variables. The algorithm is plain
%   MATLAB in estimator_step.m and the est_*.m files it calls (these get
%   hand-ported to Rust); the model is a thin wrapper: one MATLAB Function
%   block and one Unit Delay holding the whole state (bus EstimatorState).
%   Code interface: reusable function, so harnesses can reference it.

mdl = 'fsw_estimator';
fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();

define_buses();
est = estimator_params();
assignin('base', 'est', est);
estimator_buses(est);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
mdlFile = fullfile(fswDir, [mdl '.slx']);
if isfile(mdlFile)
    delete(mdlFile);
end

new_system(mdl);
load_system(mdl);

%% Solver, code interface, logging, callbacks
target = 'grt.tlc';
if license('test', 'RTW_Embedded_Coder')
    target = 'ert.tlc';
end
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '1e-3', ...
    'StopTime', '10', ...
    'SystemTargetFile', target, ...
    'CodeInterfacePackaging', 'Reusable function', ...
    'DefaultParameterBehavior', 'Tunable', ...
    'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M', ...
    'InstructionSetExtensions', 'None', ...
    'SaveTime', 'on', ...
    'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', ...
    'SaveFormat', 'Dataset', ...
    'LimitDataPoints', 'off', ...
    'ReturnWorkspaceOutputs', 'on');

% models/ on the path, the buses, `est` and the EstimatorState bus with its
% initial value est_x0 in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'addpath(fileparts(fileparts(get_param(''fsw_estimator'', ''FileName''))));'
    'setup_model_paths();'
    'define_buses();'
    'est = estimator_params();'
    'estimator_buses(est);'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''VehicleState'', ''var''), define_buses(); end'
    'if ~exist(''est'', ''var''), est = estimator_params(); end'
    'if ~exist(''EstimatorState'', ''var''), estimator_buses(est); end'
    }, newline));

%% Root inports (ICD-001), all at 1 kHz: slower sensors arrive held
inputs = {'imu', 'ImuSample'; 'mag', 'MagSample'; 'baro', 'BaroSample'; 'gps', 'GpsFix'};
for k = 1:size(inputs, 1)
    add_block('simulink/Sources/In1', [mdl '/' inputs{k, 1}], ...
        'Position', [30 48 + 60*k 60 62 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' inputs{k, 2}], 'SampleTime', '1e-3');
end

%% State and step
add_block('simulink/Discrete/Unit Delay', [mdl '/state'], ...
    'Position', [180 330 220 370], 'InitialCondition', 'est_x0', ...
    'SampleTime', '1e-3');

blk = [mdl '/estimator'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, ...
    'Position', [300 80 480 380]);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin({
    'function [vehicle_state, home_position, x_next] = estimator(imu, mag, baro, gps, x, est)'
    '% Stage-1 estimator step (estimator_step.m). State in, state out.'
    '[x_next, vehicle_state, home_position] = estimator_step(x, imu, mag, baro, gps, est);'
    }, newline);
types = {'imu', 'Bus: ImuSample'; 'mag', 'Bus: MagSample'; 'baro', 'Bus: BaroSample'
         'gps', 'Bus: GpsFix'; 'x', 'Bus: EstimatorState'; 'x_next', 'Bus: EstimatorState'
         'vehicle_state', 'Bus: VehicleState'; 'home_position', 'Bus: HomePosition'};
for k = 1:size(types, 1)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
d = chart.find('-isa', 'Stateflow.Data', 'Name', 'est');
d.Scope = 'Parameter';

%% Root outports (ICD-002)
add_block('simulink/Sinks/Out1', [mdl '/vehicle_state'], ...
    'Position', [580 113 610 127], 'OutDataTypeStr', 'Bus: VehicleState');
add_block('simulink/Sinks/Out1', [mdl '/home_position'], ...
    'Position', [580 213 610 227], 'OutDataTypeStr', 'Bus: HomePosition');

%% Wiring
for k = 1:size(inputs, 1)
    h = add_line(mdl, [inputs{k, 1} '/1'], sprintf('estimator/%d', k), 'autorouting', 'smart');
    set_param(h, 'Name', inputs{k, 1});
end
h = add_line(mdl, 'state/1', 'estimator/5', 'autorouting', 'smart');
set_param(h, 'Name', 'x');
h = add_line(mdl, 'estimator/3', 'state/1', 'autorouting', 'smart');
set_param(h, 'Name', 'x_next');
h = add_line(mdl, 'estimator/1', 'vehicle_state/1', 'autorouting', 'smart');
set_param(h, 'Name', 'vehicle_state');
h = add_line(mdl, 'estimator/2', 'home_position/1', 'autorouting', 'smart');
set_param(h, 'Name', 'home_position');

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'fsw_estimator: stage-1 estimator, complementary filters (generated by build_fsw_estimator.m; edit the script, not the diagram)'
    'FLIGHT SOFTWARE: 1 kHz discrete, single, no persistent/dynamic memory. Algorithm: estimator_step.m + est_*.m (Rust port source).'
    'In: ICD-001 ImuSample/MagSample/BaroSample/GpsFix (slow ones held at 1 kHz). Out: ICD-002 VehicleState, HomePosition.'
    'State: one Unit Delay (bus EstimatorState, estimator_state_init.m). Parameters: est (estimator_params.m, ICD-005 est.*).'
    }, newline));
note.Position = [30 420 900 500];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s (target %s)\n', mdlFile, target);
