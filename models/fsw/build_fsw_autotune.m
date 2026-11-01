%BUILD_FSW_AUTOTUNE Build fsw_autotune.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   Flight-software model, same rules as fsw_estimator: discrete 1 kHz,
%   single precision, no dynamic memory, no persistent variables. It sits
%   between fsw_rate_ctrl and fsw_allocation and passes the demand through
%   untouched outside a run. The algorithm is plain MATLAB in
%   autotune_step.m, autotune_fit.m and autotune_design.m (hand-ported to
%   Rust as autotune); the model is a thin wrapper: one MATLAB Function
%   block and one Unit Delay holding the whole state (bus AutotuneState).
%   Code interface: reusable function, so harnesses can reference it.

mdl = 'fsw_autotune';
fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

define_buses();
mode_logic_buses(mode_logic_params());
alloc_buses(alloc_params());
at = autotune_params();
assignin('base', 'at', at);
autotune_buses(at);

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

% models/ and models/fsw on the path, the buses, `at` and the
% AutotuneState bus with its initial value at_x0 in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'fswDir_ = fileparts(get_param(''fsw_autotune'', ''FileName''));'
    'addpath(fileparts(fswDir_)); addpath(fswDir_); clear fswDir_'
    'setup_model_paths();'
    'define_buses();'
    'mode_logic_buses(mode_logic_params());'
    'alloc_buses(alloc_params());'
    'at = autotune_params();'
    'autotune_buses(at);'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''TorqueThrustDemand'', ''var''), define_buses(); end'
    'if ~exist(''ModeLogicStatus'', ''var''), mode_logic_buses(mode_logic_params()); end'
    'if ~exist(''AllocLog'', ''var''), alloc_buses(alloc_params()); end'
    'if ~exist(''at'', ''var''), at = autotune_params(); end'
    'if ~exist(''AutotuneState'', ''var''), autotune_buses(at); end'
    }, newline));

%% Root inports, all at 1 kHz (external test data held, not interpolated: an
% interpolated NaN or Inf leaks into the step before it)
inputs = {'demand', 'TorqueThrustDemand'; 'vehicle_state', 'VehicleState'
          'flight_mode', 'FlightMode'; 'ml_status', 'ModeLogicStatus'
          'alloc_log_prev', 'AllocLog'};
for k = 1:size(inputs, 1)
    add_block('simulink/Sources/In1', [mdl '/' inputs{k, 1}], ...
        'Position', [30 48 + 60*k 60 62 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' inputs{k, 2}], 'SampleTime', '1e-3', ...
        'Interpolate', 'off');
end

%% State and step
add_block('simulink/Discrete/Unit Delay', [mdl '/state'], ...
    'Position', [180 330 220 370], 'InitialCondition', 'at_x0', ...
    'SampleTime', '1e-3');

blk = [mdl '/autotune'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, ...
    'Position', [300 80 480 380]);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin({
    'function [out, gains, status, s_next] = autotune(demand, vs, mode, mlst, alog, s, at)'
    '% Rate-loop autotune step (autotune_step.m). State in, state out.'
    '[s_next, out, gains, status] = autotune_step(s, demand, vs, mode, mlst, alog, at);'
    }, newline);
types = {'demand', 'Bus: TorqueThrustDemand'; 'vs', 'Bus: VehicleState'
         'mode', 'Bus: FlightMode'; 'mlst', 'Bus: ModeLogicStatus'; 'alog', 'Bus: AllocLog'
         's', 'Bus: AutotuneState'; 's_next', 'Bus: AutotuneState'
         'out', 'Bus: TorqueThrustDemand'; 'gains', 'Bus: RateGains'
         'status', 'Bus: AutotuneStatus'};
for k = 1:size(types, 1)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
d = chart.find('-isa', 'Stateflow.Data', 'Name', 'at');
d.Scope = 'Parameter';

%% Root outports (ICD-003)
outputs = {'demand_out', 'TorqueThrustDemand'; 'gains', 'RateGains'
           'status', 'AutotuneStatus'};
for k = 1:size(outputs, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' outputs{k, 1}], ...
        'Position', [580 63 + 60*k 610 77 + 60*k], 'OutDataTypeStr', ['Bus: ' outputs{k, 2}]);
end

%% Wiring
for k = 1:size(inputs, 1)
    h = add_line(mdl, [inputs{k, 1} '/1'], sprintf('autotune/%d', k), 'autorouting', 'smart');
    set_param(h, 'Name', inputs{k, 1});
end
h = add_line(mdl, 'state/1', 'autotune/6', 'autorouting', 'smart');
set_param(h, 'Name', 's');
h = add_line(mdl, 'autotune/4', 'state/1', 'autorouting', 'smart');
set_param(h, 'Name', 's_next');
for k = 1:size(outputs, 1)
    h = add_line(mdl, sprintf('autotune/%d', k), [outputs{k, 1} '/1'], 'autorouting', 'smart');
    set_param(h, 'Name', outputs{k, 1});
end

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'fsw_autotune: rate-loop autotune, stepped sine, frequency response, fit, gains (generated by build_fsw_autotune.m; edit the script, not the diagram)'
    'FLIGHT SOFTWARE: 1 kHz discrete, single, no persistent/dynamic memory. Algorithm: autotune_step.m, autotune_fit.m, autotune_design.m (Rust port source, autotune).'
    'In: ICD-003 TorqueThrustDemand, FlightMode; ICD-002 VehicleState; ModeLogicStatus; AllocLog (previous step).'
    'Out: ICD-003 TorqueThrustDemand (with the excitation), RateGains (committed at disarm), AutotuneStatus.'
    'State: one Unit Delay (bus AutotuneState, autotune_state_init.m). Parameters: at (autotune_params.m, ICD-005 at.*).'
    }, newline));
note.Position = [30 420 900 520];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s (target %s)\n', mdlFile, target);
