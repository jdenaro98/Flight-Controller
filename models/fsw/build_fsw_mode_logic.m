%BUILD_FSW_MODE_LOGIC Build fsw_mode_logic.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   Flight-software model, same rules as fsw_estimator: discrete 500 Hz
%   (with the attitude controller, so stick smoothing runs above the RC
%   packet rate), single precision, no dynamic memory, no persistent
%   variables. The algorithm is plain MATLAB in mode_logic_step.m
%   (hand-ported to Rust as modes); the model is a thin wrapper: one MATLAB
%   Function block and one Unit Delay holding the whole state (bus
%   ModeLogicState). No Stateflow: the state machine is the switch on the
%   active mode in mode_logic_step.m, which ports to Rust line by line.
%   Code interface: reusable function, so harnesses can reference it.

mdl = 'fsw_mode_logic';
fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

define_buses();
ml = mode_logic_params();
assignin('base', 'ml', ml);
mode_logic_buses(ml);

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
    'FixedStep', '2e-3', ...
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

% models/ and models/fsw on the path, the buses, `ml` and the
% ModeLogicState bus with its initial value ml_x0 in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'fswDir_ = fileparts(get_param(''fsw_mode_logic'', ''FileName''));'
    'addpath(fileparts(fswDir_)); addpath(fswDir_); clear fswDir_'
    'setup_model_paths();'
    'define_buses();'
    'ml = mode_logic_params();'
    'mode_logic_buses(ml);'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''RcInput'', ''var''), define_buses(); end'
    'if ~exist(''ml'', ''var''), ml = mode_logic_params(); end'
    'if ~exist(''ModeLogicState'', ''var''), mode_logic_buses(ml); end'
    }, newline));

%% Root inports, all at 500 Hz (external test data held, not interpolated: an
% interpolated NaN or Inf leaks into the step before it)
inputs = {'rc', 'RcInput'; 'vehicle_state', 'VehicleState'; 'battery', 'BatteryStatus'
          'demand_prev', 'TorqueThrustDemand'};
for k = 1:size(inputs, 1)
    add_block('simulink/Sources/In1', [mdl '/' inputs{k, 1}], ...
        'Position', [30 48 + 60*k 60 62 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' inputs{k, 2}], 'SampleTime', '2e-3', ...
        'Interpolate', 'off');
end

%% State and step
add_block('simulink/Discrete/Unit Delay', [mdl '/state'], ...
    'Position', [180 330 220 370], 'InitialCondition', 'ml_x0', ...
    'SampleTime', '2e-3');

blk = [mdl '/mode_logic'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, ...
    'Position', [300 80 480 380]);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin({
    'function [mode, pos_sp, att_sp, rate_sp, status, s_next] = mode_logic(rc, vs, batt, demand, s, ml)'
    '% Flight mode logic step (mode_logic_step.m). State in, state out.'
    '[s_next, mode, pos_sp, att_sp, rate_sp, status] = mode_logic_step(s, rc, vs, batt, demand, ml);'
    }, newline);
types = {'rc', 'Bus: RcInput'; 'vs', 'Bus: VehicleState'; 'batt', 'Bus: BatteryStatus'
         'demand', 'Bus: TorqueThrustDemand'; 's', 'Bus: ModeLogicState'
         's_next', 'Bus: ModeLogicState'; 'mode', 'Bus: FlightMode'
         'pos_sp', 'Bus: PositionSetpoint'; 'att_sp', 'Bus: AttitudeSetpoint'
         'rate_sp', 'Bus: RateSetpoint'; 'status', 'Bus: ModeLogicStatus'};
for k = 1:size(types, 1)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
d = chart.find('-isa', 'Stateflow.Data', 'Name', 'ml');
d.Scope = 'Parameter';

%% Root outports (ICD-003)
outputs = {'flight_mode', 'FlightMode'; 'pos_sp', 'PositionSetpoint'
           'att_sp', 'AttitudeSetpoint'; 'rate_sp', 'RateSetpoint'
           'status', 'ModeLogicStatus'};
for k = 1:size(outputs, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' outputs{k, 1}], ...
        'Position', [580 63 + 60*k 610 77 + 60*k], 'OutDataTypeStr', ['Bus: ' outputs{k, 2}]);
end

%% Wiring
for k = 1:size(inputs, 1)
    h = add_line(mdl, [inputs{k, 1} '/1'], sprintf('mode_logic/%d', k), 'autorouting', 'smart');
    set_param(h, 'Name', inputs{k, 1});
end
h = add_line(mdl, 'state/1', 'mode_logic/5', 'autorouting', 'smart');
set_param(h, 'Name', 's');
h = add_line(mdl, 'mode_logic/6', 'state/1', 'autorouting', 'smart');
set_param(h, 'Name', 's_next');
for k = 1:size(outputs, 1)
    h = add_line(mdl, sprintf('mode_logic/%d', k), [outputs{k, 1} '/1'], 'autorouting', 'smart');
    set_param(h, 'Name', outputs{k, 1});
end

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'fsw_mode_logic: arming, flight modes, failsafes, stick shaping, land detector (generated by build_fsw_mode_logic.m; edit the script, not the diagram)'
    'FLIGHT SOFTWARE: 500 Hz discrete, single, no persistent/dynamic memory. Algorithm: mode_logic_step.m (Rust port source, modes).'
    'In: ICD-001 RcInput, BatteryStatus; ICD-002 VehicleState; ICD-003 TorqueThrustDemand (previous step, hover-thrust estimate).'
    'Out: ICD-003 FlightMode, PositionSetpoint, AttitudeSetpoint (ANGLE), RateSetpoint (ACRO), ModeLogicStatus. The scheduler routes by FlightMode.flags.'
    'State: one Unit Delay (bus ModeLogicState, mode_logic_state_init.m). Parameters: ml (mode_logic_params.m, ICD-005 rc.*, batt.*, mode logic groups).'
    }, newline));
note.Position = [30 420 900 520];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s (target %s)\n', mdlFile, target);
