function h = build_rate_ctrl_harness(folder)
%BUILD_RATE_CTRL_HARNESS TEST-ONLY closed-loop harness for fsw_rate_ctrl.
%   h = build_rate_ctrl_harness(folder) builds and saves
%   harness_rate_ctrl.slx in folder (a temporary folder in the tests) and
%   returns its name. Not part of the flight software.
%
%   plant_propulsion -> plant_6dof -> plant_environment (inlined subsystems,
%   ICD-006 wiring rule) -> sensor_models (inlined, IMU anti-alias filter
%   on) -> rate transitions to 1 kHz -> fsw_estimator -> fsw_rate_ctrl
%   -> fsw_allocation (Model blocks, the FSW) -> actuator delay -> plant.
%   The AllocationStatus goes back to the controller through a Unit Delay
%   (previous step, ICD-003) and a TEST-ONLY gate (report_sat = 0 hides
%   saturation from the controller: anti-windup off).
%
%   External input: pilot (9, 1 kHz) = [rate_sp_b(3) rad/s; thrust 0..1;
%   armed; flags (FlightMode.flags as a number); inj(3)], inj being a
%   normalized torque added between the controller and allocation by a
%   TEST-ONLY block (loop measurement).
%   Actuator delay: act_delay_steps x 0.25 ms (compute + DShot on the
%   target, ICD-001 says nothing about it; 1 step by default in the tests).
%   Outputs (all logged at 1 kHz): rate_sp, vehicle_state, truth
%   (PlantTruth), demand (TorqueThrustDemand, before the injection), status
%   (RateCtrlStatus), alloc_status (as allocation reported it), alloc_log
%   (AllocLog), actuator_cmd.
%   Variables it needs: veh, pp, envp, sp, est, est_x0, rate, rate_x0,
%   alloc, alloc_x0, report_sat, act_delay_steps.
h = 'harness_rate_ctrl';
if bdIsLoaded(h)
    close_system(h, 0);
end
modelsDir = fileparts(fileparts(mfilename('fullpath')));
load_system(fullfile(modelsDir, 'plant', 'plant_propulsion.slx'));
load_system(fullfile(modelsDir, 'plant', 'plant_6dof.slx'));
load_system(fullfile(modelsDir, 'plant', 'plant_environment.slx'));
load_system(fullfile(modelsDir, 'sensors', 'sensor_models.slx'));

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

% External input and time
add_block('simulink/Sources/In1', [h '/pilot'], 'Position', [1300 363 1330 377], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '9');
add_block('simulink/Sources/Digital Clock', [h '/clk'], 'Position', [1300 320 1330 340], ...
    'SampleTime', '1e-3');

% TEST-ONLY pilot: the external vector -> ICD-003 messages
fcn(h, 'TEST_ONLY_pilot', [1400 310 1550 420], {
    'function [rate_sp, mode, inj] = TEST_ONLY_pilot(t, p)'
    '% TEST-ONLY: scripted pilot. p = [rate_sp(3); thrust; armed; flags; inj(3)].'
    't_us = uint64(round(t*1e6));'
    'rate_sp.t_us = t_us;'
    'rate_sp.rate_b_sp = single(p(1:3));'
    'rate_sp.thrust = single(p(4));'
    'armed = p(5) > 0.5;'
    'mode.t_us = t_us;'
    'mode.mode = uint8(1);                 % ACRO'
    'mode.armed = armed;'
    'mode.flags = uint16(p(6));'
    'mode.failsafe_reason = uint8(0);'
    'inj = p(7:9);'
    }, struct('rate_sp', 'Bus: RateSetpoint', 'mode', 'Bus: FlightMode'), {});

% Rate transitions to the FSW's 1 kHz (as in the estimator harness)
names = {'imu', 'mag', 'baro', 'gps'};
for k = 1:4
    add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_' names{k}], ...
        'Position', [1120 30 + 50*k 1150 50 + 50*k], 'OutPortSampleTime', '1e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end

% The flight software under test
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_estimator'], ...
    'ModelName', 'fsw_estimator', 'Position', [1250 60 1400 280]);
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_rate_ctrl'], ...
    'ModelName', 'fsw_rate_ctrl', 'Position', [1650 60 1800 280]);
add_block('simulink/Discrete/Unit Delay', [h '/alloc_prev'], ...
    'Position', [1700 400 1740 440], 'InitialCondition', '0', 'SampleTime', '1e-3');

% TEST-ONLY torque injection, allocation, then the actuator delay at the
% ICD-004 boundary
fcn(h, 'TEST_ONLY_inject', [1850 60 1870 110], {
    'function out = TEST_ONLY_inject(demand, inj)'
    '% TEST-ONLY: adds a normalized torque between the controller and allocation.'
    'out = demand;'
    'out.torque_b = demand.torque_b + single(inj);'
    }, struct('demand', 'Bus: TorqueThrustDemand', 'out', 'Bus: TorqueThrustDemand'), {});
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_allocation'], ...
    'ModelName', 'fsw_allocation', 'Position', [1900 60 2050 200]);
fcn(h, 'TEST_ONLY_sat_gate', [1800 400 1820 440], {
    'function out = TEST_ONLY_sat_gate(status, report_sat)'
    '% TEST-ONLY: report_sat = 0 hides saturation from the rate controller.'
    'out = status;'
    'out.saturated = status.saturated & report_sat > 0.5;'
    }, struct('status', 'Bus: AllocationStatus', 'out', 'Bus: AllocationStatus'), {'report_sat'});
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_act'], ...
    'Position', [2150 60 2180 90], 'OutPortSampleTime', '0.25e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Discrete/Delay', [h '/act_delay'], ...
    'Position', [2230 55 2270 95], 'DelayLength', 'act_delay_steps', ...
    'InitialCondition', '0', 'SampleTime', '0.25e-3');

% Outputs, all logged at 1 kHz
outs = {'rate_sp', 'RateSetpoint'; 'vehicle_state', 'VehicleState'
        'truth', 'PlantTruth'; 'demand', 'TorqueThrustDemand'
        'status', 'RateCtrlStatus'; 'alloc_status', 'AllocationStatus'
        'actuator_cmd', 'ActuatorCommand'; 'alloc_log', 'AllocLog'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [h '/' outs{k, 1}], ...
        'Position', [2400 140 + 50*k 2430 154 + 50*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}], 'SampleTime', '1e-3');
end
add_block('simulink/Sinks/Terminator', [h '/term_motor'], 'Position', [650 220 670 240]);
add_block('simulink/Sinks/Terminator', [h '/term_vstate'], 'Position', [900 250 920 270]);
add_block('simulink/Sinks/Terminator', [h '/term_euler'], 'Position', [900 280 920 300]);
add_block('simulink/Sinks/Terminator', [h '/term_turb'], 'Position', [900 330 920 350]);
add_block('simulink/Sinks/Terminator', [h '/term_home'], 'Position', [1450 250 1470 270]);

% Wiring: [source, destination, signal name]
w = {'act_delay/1', 'propulsion/1', 'actuator_cmd'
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
     'rt_imu/1', 'fsw_estimator/1', 'imu'
     'rt_mag/1', 'fsw_estimator/2', 'mag'
     'rt_baro/1', 'fsw_estimator/3', 'baro'
     'rt_gps/1', 'fsw_estimator/4', 'gps'
     'fsw_estimator/2', 'term_home/1', 'home_position'
     'clk/1', 'TEST_ONLY_pilot/1', 't'
     'pilot/1', 'TEST_ONLY_pilot/2', 'pilot'
     'TEST_ONLY_pilot/1', 'fsw_rate_ctrl/1', 'rate_sp'
     'fsw_estimator/1', 'fsw_rate_ctrl/2', 'vehicle_state'
     'TEST_ONLY_pilot/2', 'fsw_rate_ctrl/3', 'flight_mode'
     'alloc_prev/1', 'fsw_rate_ctrl/4', 'alloc_status_prev'
     'fsw_rate_ctrl/1', 'TEST_ONLY_inject/1', 'demand'
     'TEST_ONLY_pilot/3', 'TEST_ONLY_inject/2', 'inj'
     'TEST_ONLY_inject/1', 'fsw_allocation/1', 'demand_inj'
     'TEST_ONLY_pilot/2', 'fsw_allocation/2', 'flight_mode'
     'fsw_allocation/1', 'rt_act/1', 'actuator_cmd'
     'rt_act/1', 'act_delay/1', 'actuator_cmd_fast'
     'fsw_allocation/2', 'TEST_ONLY_sat_gate/1', 'alloc_status'
     'TEST_ONLY_sat_gate/1', 'alloc_prev/1', 'alloc_status_fb'
     'TEST_ONLY_pilot/1', 'rate_sp/1', 'rate_sp'
     'fsw_estimator/1', 'vehicle_state/1', 'vehicle_state'
     'fsw_rate_ctrl/1', 'demand/1', 'demand'
     'fsw_rate_ctrl/2', 'status/1', 'status'
     'fsw_allocation/2', 'alloc_status/1', 'alloc_status'
     'fsw_allocation/1', 'actuator_cmd/1', 'actuator_cmd'
     'fsw_allocation/3', 'alloc_log/1', 'alloc_log'};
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
