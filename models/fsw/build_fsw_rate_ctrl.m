%BUILD_FSW_RATE_CTRL Build fsw_rate_ctrl.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   Flight-software model, same rules as fsw_estimator: discrete 1 kHz,
%   single precision, no dynamic memory, no persistent variables. The
%   algorithm is plain MATLAB in rate_ctrl_step.m (hand-ported to Rust as
%   control::rate); the model is a thin wrapper: one MATLAB Function block
%   and one Unit Delay holding the whole state (bus RateCtrlState).
%   Code interface: reusable function, so harnesses can reference it.

mdl = 'fsw_rate_ctrl';
fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

define_buses();
rate = rate_ctrl_params();
assignin('base', 'rate', rate);
rate_ctrl_buses(rate);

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

% models/ and models/fsw on the path, the buses, `rate` and the
% RateCtrlState bus with its initial value rate_x0 in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'fswDir_ = fileparts(get_param(''fsw_rate_ctrl'', ''FileName''));'
    'addpath(fileparts(fswDir_)); addpath(fswDir_); clear fswDir_'
    'setup_model_paths();'
    'define_buses();'
    'rate = rate_ctrl_params();'
    'rate_ctrl_buses(rate);'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''RateSetpoint'', ''var''), define_buses(); end'
    'if ~exist(''rate'', ''var''), rate = rate_ctrl_params(); end'
    'if ~exist(''RateCtrlState'', ''var''), rate_ctrl_buses(rate); end'
    }, newline));

%% Root inports, all at 1 kHz
inputs = {'rate_sp', 'RateSetpoint'; 'vehicle_state', 'VehicleState'
          'flight_mode', 'FlightMode'; 'alloc_status', 'AllocationStatus'};
for k = 1:size(inputs, 1)
    add_block('simulink/Sources/In1', [mdl '/' inputs{k, 1}], ...
        'Position', [30 48 + 60*k 60 62 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' inputs{k, 2}], 'SampleTime', '1e-3');
end

%% State and step
add_block('simulink/Discrete/Unit Delay', [mdl '/state'], ...
    'Position', [180 330 220 370], 'InitialCondition', 'rate_x0', ...
    'SampleTime', '1e-3');

blk = [mdl '/rate_ctrl'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, ...
    'Position', [300 80 480 380]);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin({
    'function [demand, status, s_next] = rate_ctrl(sp, vs, mode, alloc, s, rate)'
    '% Body-rate PID step (rate_ctrl_step.m). State in, state out.'
    '[s_next, demand, status] = rate_ctrl_step(s, sp, vs, mode, alloc, rate);'
    }, newline);
types = {'sp', 'Bus: RateSetpoint'; 'vs', 'Bus: VehicleState'
         'mode', 'Bus: FlightMode'; 'alloc', 'Bus: AllocationStatus'
         's', 'Bus: RateCtrlState'; 's_next', 'Bus: RateCtrlState'
         'demand', 'Bus: TorqueThrustDemand'; 'status', 'Bus: RateCtrlStatus'};
for k = 1:size(types, 1)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
d = chart.find('-isa', 'Stateflow.Data', 'Name', 'rate');
d.Scope = 'Parameter';

%% Root outports (ICD-003)
add_block('simulink/Sinks/Out1', [mdl '/torque_thrust'], ...
    'Position', [580 113 610 127], 'OutDataTypeStr', 'Bus: TorqueThrustDemand');
add_block('simulink/Sinks/Out1', [mdl '/status'], ...
    'Position', [580 213 610 227], 'OutDataTypeStr', 'Bus: RateCtrlStatus');

%% Wiring
for k = 1:size(inputs, 1)
    h = add_line(mdl, [inputs{k, 1} '/1'], sprintf('rate_ctrl/%d', k), 'autorouting', 'smart');
    set_param(h, 'Name', inputs{k, 1});
end
h = add_line(mdl, 'state/1', 'rate_ctrl/5', 'autorouting', 'smart');
set_param(h, 'Name', 's');
h = add_line(mdl, 'rate_ctrl/3', 'state/1', 'autorouting', 'smart');
set_param(h, 'Name', 's_next');
h = add_line(mdl, 'rate_ctrl/1', 'torque_thrust/1', 'autorouting', 'smart');
set_param(h, 'Name', 'torque_thrust');
h = add_line(mdl, 'rate_ctrl/2', 'status/1', 'autorouting', 'smart');
set_param(h, 'Name', 'status');

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'fsw_rate_ctrl: body-rate PID (generated by build_fsw_rate_ctrl.m; edit the script, not the diagram)'
    'FLIGHT SOFTWARE: 1 kHz discrete, single, no persistent/dynamic memory. Algorithm: rate_ctrl_step.m (Rust port source, control::rate).'
    'In: ICD-003 RateSetpoint, FlightMode, AllocationStatus (previous step); ICD-002 VehicleState. Out: ICD-003 TorqueThrustDemand, RateCtrlStatus.'
    'State: one Unit Delay (bus RateCtrlState, rate_ctrl_state_init.m). Parameters: rate (rate_ctrl_params.m, ICD-005 rate.*).'
    }, newline));
note.Position = [30 420 900 500];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s (target %s)\n', mdlFile, target);
