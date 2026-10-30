%BUILD_FSW_ALLOCATION Build fsw_allocation.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   Flight-software model, same rules as fsw_estimator: discrete 1 kHz,
%   single precision, no dynamic memory, no persistent variables. The
%   algorithm is plain MATLAB in alloc_step.m (hand-ported to Rust as
%   allocation); the model is a thin wrapper: one MATLAB Function block
%   and one Unit Delay holding the whole state (bus AllocState). The mixer
%   matrix is a parameter computed from the frame geometry by alloc_init.m
%   (alloc_params.m), as the flight core does at boot.
%   Code interface: reusable function, so harnesses can reference it.

mdl = 'fsw_allocation';
fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

define_buses();
alloc = alloc_params();
assignin('base', 'alloc', alloc);
alloc_buses(alloc);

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

% models/ and models/fsw on the path, the buses, `alloc` and the
% AllocState bus with its initial value alloc_x0 in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'fswDir_ = fileparts(get_param(''fsw_allocation'', ''FileName''));'
    'addpath(fileparts(fswDir_)); addpath(fswDir_); clear fswDir_'
    'setup_model_paths();'
    'define_buses();'
    'alloc = alloc_params();'
    'alloc_buses(alloc);'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''TorqueThrustDemand'', ''var''), define_buses(); end'
    'if ~exist(''alloc'', ''var''), alloc = alloc_params(); end'
    'if ~exist(''AllocState'', ''var''), alloc_buses(alloc); end'
    }, newline));

%% Root inports, all at 1 kHz (external test data held, not interpolated: an
% interpolated NaN or Inf leaks into the step before it)
inputs = {'demand', 'TorqueThrustDemand'; 'flight_mode', 'FlightMode'};
for k = 1:size(inputs, 1)
    add_block('simulink/Sources/In1', [mdl '/' inputs{k, 1}], ...
        'Position', [30 48 + 60*k 60 62 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' inputs{k, 2}], 'SampleTime', '1e-3', ...
        'Interpolate', 'off');
end

%% State and step
add_block('simulink/Discrete/Unit Delay', [mdl '/state'], ...
    'Position', [180 230 220 270], 'InitialCondition', 'alloc_x0', ...
    'SampleTime', '1e-3');

blk = [mdl '/allocation'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, ...
    'Position', [300 80 480 280]);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin({
    'function [cmd, status, log, s_next] = allocation(demand, mode, s, alloc)'
    '% Control allocation step (alloc_step.m). State in, state out.'
    '[s_next, cmd, status, log] = alloc_step(s, demand, mode, alloc);'
    }, newline);
types = {'demand', 'Bus: TorqueThrustDemand'; 'mode', 'Bus: FlightMode'
         's', 'Bus: AllocState'; 's_next', 'Bus: AllocState'
         'cmd', 'Bus: ActuatorCommand'; 'status', 'Bus: AllocationStatus'
         'log', 'Bus: AllocLog'};
for k = 1:size(types, 1)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
d = chart.find('-isa', 'Stateflow.Data', 'Name', 'alloc');
d.Scope = 'Parameter';

%% Root outports (ICD-004, ICD-003)
outputs = {'actuator_cmd', 'ActuatorCommand'; 'alloc_status', 'AllocationStatus'
           'log', 'AllocLog'};
for k = 1:size(outputs, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' outputs{k, 1}], ...
        'Position', [580 63 + 60*k 610 77 + 60*k], 'OutDataTypeStr', ['Bus: ' outputs{k, 2}]);
end

%% Wiring
for k = 1:size(inputs, 1)
    h = add_line(mdl, [inputs{k, 1} '/1'], sprintf('allocation/%d', k), 'autorouting', 'smart');
    set_param(h, 'Name', inputs{k, 1});
end
h = add_line(mdl, 'state/1', 'allocation/3', 'autorouting', 'smart');
set_param(h, 'Name', 's');
h = add_line(mdl, 'allocation/4', 'state/1', 'autorouting', 'smart');
set_param(h, 'Name', 's_next');
for k = 1:size(outputs, 1)
    h = add_line(mdl, sprintf('allocation/%d', k), [outputs{k, 1} '/1'], 'autorouting', 'smart');
    set_param(h, 'Name', outputs{k, 1});
end

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'fsw_allocation: torque/thrust demand -> motor commands (generated by build_fsw_allocation.m; edit the script, not the diagram)'
    'FLIGHT SOFTWARE: 1 kHz discrete, single, no persistent/dynamic memory. Algorithm: alloc_step.m (Rust port source, allocation).'
    'In: ICD-003 TorqueThrustDemand, FlightMode (armed, bit5 airmode). Out: ICD-004 ActuatorCommand, ICD-003 AllocationStatus (to the rate controller, next step), AllocLog.'
    'State: one Unit Delay (bus AllocState, alloc_state_init.m). Parameters: alloc (alloc_params.m: ICD-005 frame/prop geometry, mixer from alloc_init.m).'
    }, newline));
note.Position = [30 320 900 400];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s (target %s)\n', mdlFile, target);
