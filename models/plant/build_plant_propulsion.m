%BUILD_PLANT_PROPULSION Build plant_propulsion.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   ActuatorCommand (ICD-004) -> ESC map -> first-order motor speed -> rotor
%   thrust and drag torque -> BodyWrench (ICD-006) and MotorState (ICD-006).
%   Vectorized over the 8 command slots. The 8 motor speeds live in one
%   visible Integrator; MATLAB Function blocks only do algebra.

mdl = 'plant_propulsion';
plantDir = fileparts(mfilename('fullpath'));
addpath(fileparts(plantDir));
setup_model_paths();

define_buses();
assignin('base', 'pp', propulsion_params());

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
mdlFile = fullfile(plantDir, [mdl '.slx']);
if isfile(mdlFile)
    delete(mdlFile);
end

new_system(mdl);
load_system(mdl);

%% Solver, logging and callbacks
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

% The model needs models/common, models/lib and this folder on the path, the
% bus objects, and `pp` in the base workspace. Load them when the model
% opens, and again before each run in case the workspace was cleared.
set_param(mdl, 'PostLoadFcn', strjoin({
    'addpath(fileparts(fileparts(get_param(''plant_propulsion'', ''FileName''))));'
    'setup_model_paths();'
    'define_buses();'
    'pp = propulsion_params();'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''MotorState'', ''var''), define_buses(); end'
    'if ~exist(''pp'', ''var''), pp = propulsion_params(); end'
    }, newline));

%% Root inports
% The command is a 1 kHz sampled signal: hold it between samples instead of
% interpolating (interpolation is also meaningless for uint64/boolean fields).
add_block('simulink/Sources/In1', [mdl '/actuator_cmd'], ...
    'Position', [30 103 60 117], 'OutDataTypeStr', 'Bus: ActuatorCommand', ...
    'Interpolate', 'off');
add_block('simulink/Sources/In1', [mdl '/env'], ...
    'Position', [30 313 60 327], 'OutDataTypeStr', 'Bus: EnvState');

%% Algebra: command to target speed
addFcn(mdl, 'esc_command', [150 70 310 150], {
    'function u_esc = esc_command(cmd, pp)'
    '% ESC output per slot: idle when armed at zero command, full at 1. Zero'
    '% when disarmed and in slots at or past num_motors.'
    'u = min(max(double(cmd.motor), 0), 1);'
    'active = (1:8).'' <= double(cmd.num_motors);'
    'u_esc = double(cmd.armed) * (pp.prop.idle + (1 - pp.prop.idle)*u) .* active;'
    }, struct('cmd', 'Bus: ActuatorCommand'));

addFcn(mdl, 'speed_target', [370 70 530 150], {
    'function omega_ss = speed_target(u_esc, pp)'
    '% Plant thrust curve (truth): normalized thrust is a blend of linear and'
    '% quadratic in u_esc, and thrust ~ omega^2, so omega_ss ~ sqrt(thrust).'
    '% plant_thrust_curve = 1 gives omega_ss = omega_max*u_esc.'
    'e = pp.prop.plant_thrust_curve;'
    'thrust_norm = (1 - e)*u_esc + e*u_esc.^2;'
    'omega_ss = pp.prop.omega_max * sqrt(max(thrust_norm, 0));'
    }, struct());

%% Algebra: state derivative
addFcn(mdl, 'motor_lag', [590 70 750 150], {
    'function omegadot = motor_lag(omega_ss, omega, pp)'
    '% First-order motor response to the target speed.'
    'omegadot = (omega_ss - omega) / pp.prop.tau_motor;'
    }, struct());

%% State: 8 motor speeds, clamped at zero (props do not reverse)
add_block('simulink/Continuous/Integrator', [mdl '/int_omega'], ...
    'Position', [810 92 850 128], 'InitialCondition', 'pp.sim.omega0', ...
    'LimitOutput', 'on', 'LowerSaturationLimit', '0', ...
    'UpperSaturationLimit', 'inf');

%% Algebra: loads and outputs
addFcn(mdl, 'rotor_loads', [590 250 750 350], {
    'function [thrust, torque] = rotor_loads(omega, env, pp)'
    '% Thrust and prop drag torque per motor, optionally scaled by air density.'
    'scale = 1;'
    'if pp.sim.rho_scaling'
    '    scale = env.rho / pp.sim.rho_ref;'
    'end'
    'thrust = scale * pp.prop.kt * omega.^2;'
    'torque = scale * pp.prop.kq * omega.^2;'
    }, struct('env', 'Bus: EnvState'));

addFcn(mdl, 'body_wrench', [830 230 990 310], {
    'function wrench = body_wrench(thrust, torque, pp)'
    '% Sum the motors into a force and moment at the CG (models/lib/geometry).'
    '[force_b, moment_b] = motor_wrench(thrust, torque, pp.frame.motor_pos_b, ...'
    '    pp.frame.motor_axis_b, pp.frame.motor_dir, pp.frame.num_motors);'
    'wrench.force_b = force_b;'
    'wrench.moment_b = moment_b;'
    }, struct('wrench', 'Bus: BodyWrench'));

addFcn(mdl, 'pack_motor_state', [830 350 990 430], {
    'function motor_state = pack_motor_state(omega, thrust, pp)'
    '% MotorState (ICD-006). Battery voltage is constant until sag is modeled.'
    'motor_state.omega = omega;'
    'motor_state.thrust = thrust;'
    'motor_state.batt_v = pp.batt.cells * pp.batt.v_cell_nominal;'
    }, struct('motor_state', 'Bus: MotorState'));

%% Root outports
add_block('simulink/Sinks/Out1', [mdl '/wrench'], ...
    'Position', [1070 263 1100 277], 'OutDataTypeStr', 'Bus: BodyWrench');
add_block('simulink/Sinks/Out1', [mdl '/motor_state'], ...
    'Position', [1070 383 1100 397], 'OutDataTypeStr', 'Bus: MotorState');

%% Wiring
wire(mdl, 'actuator_cmd/1', {'esc_command/1'}, 'actuator_cmd');
wire(mdl, 'env/1', {'rotor_loads/2'}, 'env');
wire(mdl, 'esc_command/1', {'speed_target/1'}, 'u_esc');
wire(mdl, 'speed_target/1', {'motor_lag/1'}, 'omega_ss');
wire(mdl, 'motor_lag/1', {'int_omega/1'}, 'omegadot');
wire(mdl, 'int_omega/1', {'motor_lag/2', 'rotor_loads/1', ...
    'pack_motor_state/1'}, 'omega');
wire(mdl, 'rotor_loads/1', {'body_wrench/1', 'pack_motor_state/2'}, 'thrust');
wire(mdl, 'rotor_loads/2', {'body_wrench/2'}, 'torque');
wire(mdl, 'body_wrench/1', {'wrench/1'}, 'wrench');
wire(mdl, 'pack_motor_state/1', {'motor_state/1'}, 'motor_state');

%% Signal logging on the key internal signals (root outputs are saved in yout)
logged = {'esc_command', 'speed_target', 'int_omega'};
for k = 1:numel(logged)
    ph = get_param([mdl '/' logged{k}], 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on');
end

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'plant_propulsion: ESC + motor + prop truth model (generated by build_plant_propulsion.m; edit the script, not the diagram)'
    'ActuatorCommand (ICD-004) -> u_esc (idle, armed, num_motors mask) -> omega_ss (plant thrust curve) -> 1st-order lag -> T, Q = k*omega^2.'
    'Wrench: models/lib/geometry/motor_wrench.m. Motor order follows PX4 (ICD-005). Yaw reaction +dir_i*Q_i on body z (ICD-000).'
    'Parameters: base-workspace struct pp (propulsion_params.m). Buses: models/common/define_buses.m. Solver: ode4, 0.25 ms.'
    }, newline));
note.Position = [30 480 900 560];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s\n', mdlFile);

%% Local functions
function addFcn(mdl, name, pos, codeLines, dataTypes)
% Add a MATLAB Function block, set its code, make `pp` a parameter (not a
% port), and set the bus types listed in dataTypes (name -> type string).
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(codeLines, newline);
pp = chart.find('-isa', 'Stateflow.Data', 'Name', 'pp');
if ~isempty(pp)
    pp.Scope = 'Parameter';
end
names = fieldnames(dataTypes);
for k = 1:numel(names)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', names{k});
    d.DataType = dataTypes.(names{k});
end
end

function wire(mdl, src, dsts, signalName)
% Draw one line per destination from the same source port, then name it.
for k = 1:numel(dsts)
    h = add_line(mdl, src, dsts{k}, 'autorouting', 'smart');
end
set_param(h, 'Name', signalName);
end
