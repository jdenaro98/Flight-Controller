function h = build_att_ctrl_harness(folder)
%BUILD_ATT_CTRL_HARNESS TEST-ONLY closed-loop harness for fsw_attitude_ctrl.
%   h = build_att_ctrl_harness(folder) builds and saves
%   harness_att_ctrl.slx in folder (a temporary folder in the tests) and
%   returns its name. Not part of the flight software.
%
%   The rate controller harness (build_rate_ctrl_harness.m) with
%   fsw_attitude_ctrl in front of fsw_rate_ctrl: plant_propulsion ->
%   plant_6dof -> plant_environment (inlined subsystems, ICD-006 wiring
%   rule) -> sensor_models (inlined) -> rate transitions to 1 kHz ->
%   fsw_estimator -> rate transitions to 500 Hz -> fsw_attitude_ctrl ->
%   rate transition (zero-order hold) to 1 kHz -> fsw_rate_ctrl (Model
%   blocks, the FSW) -> TEST-ONLY mixer (test_mixer_step.m, stands in for
%   fsw_allocation) -> actuator delay -> plant. The mixer's
%   AllocationStatus goes back to the rate controller through a Unit Delay
%   (previous step, ICD-003).
%
%   VehicleState switch at the ICD-002 boundary (plan, M2): use_truth = 1
%   feeds plant_6dof's truth copy to both controllers, 0 feeds
%   fsw_estimator. The estimate is logged either way (est_state).
%
%   External input: pilot (11, 1 kHz) = [q_nb_sp(4); yaw_rate_ff rad/s;
%   thrust 0..1; armed; flags (FlightMode.flags as a number); inj(3)], inj
%   being a body-rate setpoint in rad/s added between the two controllers
%   (outer-loop measurement).
%   Actuator delay: act_delay_steps x 0.25 ms (compute + DShot on the
%   target, ICD-001 says nothing about it; 1 step by default in the tests).
%   Outputs (logged at 1 kHz, att_status at 500 Hz): att_sp, rate_sp (into
%   the rate controller, injection included), vehicle_state (what the
%   controllers saw), est_state (fsw_estimator's output), truth
%   (PlantTruth), demand (TorqueThrustDemand), att_status (AttCtrlStatus),
%   alloc_status, actuator_cmd.
%   Variables it needs: veh, pp, envp, sp, est, est_x0, att, rate, rate_x0,
%   mix, act_delay_steps, use_truth.
h = 'harness_att_ctrl';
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
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '11');
add_block('simulink/Sources/Digital Clock', [h '/clk'], 'Position', [1300 320 1330 340], ...
    'SampleTime', '1e-3');

% TEST-ONLY pilot: the external vector -> ICD-003 messages
fcn(h, 'TEST_ONLY_pilot', [1400 310 1550 420], {
    'function [att_sp, mode, inj, armed] = TEST_ONLY_pilot(t, p)'
    '% TEST-ONLY: scripted pilot.'
    '% p = [q_nb_sp(4); yaw_rate_ff; thrust; armed; flags; inj(3)].'
    't_us = uint64(round(t*1e6));'
    'att_sp.t_us = t_us;'
    'att_sp.q_nb_sp = single(p(1:4));'
    'att_sp.yaw_rate_ff = single(p(5));'
    'att_sp.thrust = single(p(6));'
    'armed = p(7) > 0.5;'
    'mode.t_us = t_us;'
    'mode.mode = uint8(2);                 % ANGLE'
    'mode.armed = armed;'
    'mode.flags = uint16(p(8));'
    'mode.failsafe_reason = uint8(0);'
    'inj = single(p(9:11));'
    }, struct('att_sp', 'Bus: AttitudeSetpoint', 'mode', 'Bus: FlightMode', ...
              'inj', 'single'), {});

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
% ICD-002 boundary: truth or estimate into the controllers
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_vtruth'], ...
    'Position', [1250 330 1280 360], 'OutPortSampleTime', '1e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
fcn(h, 'state_source', [1420 300 1450 360], {
    'function vs = state_source(truth, est, use_truth)'
    '% TEST-ONLY: truth or estimated VehicleState into the controllers.'
    'if use_truth > 0.5'
    '    vs = truth;'
    'else'
    '    vs = est;'
    'end'
    }, struct('truth', 'Bus: VehicleState', 'est', 'Bus: VehicleState', ...
              'vs', 'Bus: VehicleState'), {'use_truth'});

% 1 kHz -> 500 Hz into the attitude controller, 500 Hz -> 1 kHz out of it
slow = {'att_sp', 'vstate', 'mode'};
for k = 1:3
    add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_' slow{k} '_500'], ...
        'Position', [1460 30 + 50*k 1490 50 + 50*k], 'OutPortSampleTime', '2e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_attitude_ctrl'], ...
    'ModelName', 'fsw_attitude_ctrl', 'Position', [1520 60 1600 200]);
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_rate_sp_1k'], ...
    'Position', [1610 80 1630 100], 'OutPortSampleTime', '1e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
fcn(h, 'TEST_ONLY_inject', [1620 150 1640 200], {
    'function out = TEST_ONLY_inject(rate_sp, inj)'
    '% TEST-ONLY: adds a body-rate injection to the attitude loop output.'
    'out = rate_sp;'
    'out.rate_b_sp = rate_sp.rate_b_sp + inj;'
    }, struct('rate_sp', 'Bus: RateSetpoint', 'out', 'Bus: RateSetpoint', ...
              'inj', 'single'), {});
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_rate_ctrl'], ...
    'ModelName', 'fsw_rate_ctrl', 'Position', [1650 60 1800 280]);
add_block('simulink/Discrete/Unit Delay', [h '/alloc_prev'], ...
    'Position', [1700 400 1740 440], 'InitialCondition', '0', 'SampleTime', '1e-3');

% TEST-ONLY mixer, then the actuator delay at the ICD-004 boundary
fcn(h, 'TEST_ONLY_mixer', [1900 60 2050 200], {
    'function [cmd, alloc] = TEST_ONLY_mixer(demand, armed, mix)'
    '% TEST-ONLY stand-in for fsw_allocation (test_mixer_step.m). NOT FSW.'
    '[cmd, alloc] = test_mixer_step(demand, zeros(3, 1), armed, mix);'
    }, struct('demand', 'Bus: TorqueThrustDemand', 'cmd', 'Bus: ActuatorCommand', ...
              'alloc', 'Bus: AllocationStatus'), {'mix'});
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_act'], ...
    'Position', [2150 60 2180 90], 'OutPortSampleTime', '0.25e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Discrete/Delay', [h '/act_delay'], ...
    'Position', [2230 55 2270 95], 'DelayLength', 'act_delay_steps', ...
    'InitialCondition', '0', 'SampleTime', '0.25e-3');

% Outputs, all logged at 1 kHz
outs = {'att_sp', 'AttitudeSetpoint', '1e-3'; 'rate_sp', 'RateSetpoint', '1e-3'
        'vehicle_state', 'VehicleState', '1e-3'; 'est_state', 'VehicleState', '1e-3'
        'truth', 'PlantTruth', '1e-3'
        'demand', 'TorqueThrustDemand', '1e-3'; 'att_status', 'AttCtrlStatus', '2e-3'
        'alloc_status', 'AllocationStatus', '1e-3'
        'actuator_cmd', 'ActuatorCommand', '1e-3'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [h '/' outs{k, 1}], ...
        'Position', [2400 140 + 50*k 2430 154 + 50*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}], 'SampleTime', outs{k, 3});
end
add_block('simulink/Sinks/Terminator', [h '/term_rate_status'], 'Position', [1850 250 1870 270]);
add_block('simulink/Sinks/Terminator', [h '/term_motor'], 'Position', [650 220 670 240]);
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
     'body/1', 'rt_vtruth/1', 'vehicle_state_truth'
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
     'TEST_ONLY_pilot/1', 'rt_att_sp_500/1', 'att_sp'
     'rt_vtruth/1', 'state_source/1', 'vehicle_state_truth_1k'
     'fsw_estimator/1', 'state_source/2', 'est_state'
     'fsw_estimator/1', 'est_state/1', 'est_state'
     'state_source/1', 'rt_vstate_500/1', 'vehicle_state'
     'TEST_ONLY_pilot/2', 'rt_mode_500/1', 'flight_mode'
     'rt_att_sp_500/1', 'fsw_attitude_ctrl/1', 'att_sp_500'
     'rt_vstate_500/1', 'fsw_attitude_ctrl/2', 'vehicle_state_500'
     'rt_mode_500/1', 'fsw_attitude_ctrl/3', 'flight_mode_500'
     'fsw_attitude_ctrl/1', 'rt_rate_sp_1k/1', 'att_rate_sp'
     'rt_rate_sp_1k/1', 'TEST_ONLY_inject/1', 'att_rate_sp_1k'
     'TEST_ONLY_pilot/3', 'TEST_ONLY_inject/2', 'inj'
     'TEST_ONLY_inject/1', 'fsw_rate_ctrl/1', 'rate_sp'
     'state_source/1', 'fsw_rate_ctrl/2', 'vehicle_state'
     'TEST_ONLY_pilot/2', 'fsw_rate_ctrl/3', 'flight_mode'
     'alloc_prev/1', 'fsw_rate_ctrl/4', 'alloc_status_prev'
     'fsw_rate_ctrl/1', 'TEST_ONLY_mixer/1', 'demand'
     'TEST_ONLY_pilot/4', 'TEST_ONLY_mixer/2', 'armed'
     'TEST_ONLY_mixer/1', 'rt_act/1', 'actuator_cmd'
     'rt_act/1', 'act_delay/1', 'actuator_cmd_fast'
     'TEST_ONLY_mixer/2', 'alloc_prev/1', 'alloc_status'
     'TEST_ONLY_pilot/1', 'att_sp/1', 'att_sp'
     'TEST_ONLY_inject/1', 'rate_sp/1', 'rate_sp'
     'state_source/1', 'vehicle_state/1', 'vehicle_state'
     'fsw_rate_ctrl/1', 'demand/1', 'demand'
     'fsw_rate_ctrl/2', 'term_rate_status/1', 'rate_status'
     'fsw_attitude_ctrl/2', 'att_status/1', 'att_status'
     'TEST_ONLY_mixer/2', 'alloc_status/1', 'alloc_status'
     'TEST_ONLY_mixer/1', 'actuator_cmd/1', 'actuator_cmd'};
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
