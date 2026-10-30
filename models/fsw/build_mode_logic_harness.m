function h = build_mode_logic_harness(folder)
%BUILD_MODE_LOGIC_HARNESS TEST-ONLY closed-loop harness for fsw_mode_logic.
%   h = build_mode_logic_harness(folder) builds and saves
%   harness_mode_logic.slx in folder (a temporary folder in the tests) and
%   returns its name. Not part of the flight software, except for the two
%   routing blocks, which are what the scheduler does (Rust: scheduler).
%
%   The position controller harness (build_pos_ctrl_harness.m) with
%   fsw_mode_logic (500 Hz) in charge instead of a scripted setpoint:
%   plant_propulsion -> plant_6dof -> plant_environment (inlined
%   subsystems, ICD-006 wiring rule) -> sensor_models (inlined) -> rate
%   transitions to 1 kHz -> fsw_estimator -> fsw_mode_logic (500 Hz) ->
%   fsw_pos_ctrl (50 Hz) -> fsw_attitude_ctrl (500 Hz) -> fsw_rate_ctrl ->
%   fsw_allocation (Model blocks, the FSW) -> actuator delay -> plant.
%   Routing (ICD-003): fsw_attitude_ctrl gets fsw_pos_ctrl's
%   AttitudeSetpoint when FlightMode.flags bit2 is set, mode logic's
%   (ANGLE) otherwise; fsw_rate_ctrl gets fsw_attitude_ctrl's RateSetpoint
%   when bit1 is set, mode logic's (ACRO) otherwise. The rate controller's
%   TorqueThrustDemand goes back to mode logic through a Unit Delay
%   (previous step, hover-thrust estimate), the AllocationStatus to the
%   rate controller likewise.
%
%   VehicleState switch at the ICD-002 boundary: use_truth = 1 feeds
%   plant_6dof's truth copy to mode logic and the controllers, 0 feeds
%   fsw_estimator.
%
%   External inputs (1 kHz): rc_in (18) = [channels(16); failsafe; valid],
%   the ICD-001 RcInput as the receiver driver delivers it, sampled every
%   rc_period s (the RC packet rate); batt_in (2) = [voltage_v; valid].
%   Actuator delay: act_delay_steps x 0.25 ms.
%   Outputs: flight_mode, ml_status, ml_pos_sp (500 Hz), att_sp (routed,
%   500 Hz), rate_sp (routed, 1 kHz), vehicle_state, est_state, truth
%   (PlantTruth), demand, pos_status (50 Hz), alloc_status, actuator_cmd,
%   alloc_log.
%   Variables it needs: veh, pp, envp, sp, est, est_x0, ml, ml_x0, pos,
%   pos_x0, att, rate, rate_x0, alloc, alloc_x0, act_delay_steps,
%   use_truth, rc_period.
h = 'harness_mode_logic';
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

% External inputs and time
add_block('simulink/Sources/In1', [h '/rc_in'], 'Position', [1300 363 1330 377], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '18');
add_block('simulink/Sources/In1', [h '/batt_in'], 'Position', [1300 403 1330 417], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '2');
add_block('simulink/Sources/Digital Clock', [h '/clk'], 'Position', [1300 320 1330 340], ...
    'SampleTime', '1e-3');

% TEST-ONLY receiver and battery monitor: the external vectors -> ICD-001
% messages, the RC at its packet rate, then held at 500 Hz.
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_rc_pkt'], ...
    'Position', [1340 360 1360 380], 'OutPortSampleTime', 'rc_period', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_rc_clk'], ...
    'Position', [1340 320 1360 340], 'OutPortSampleTime', 'rc_period', ...
    'Integrity', 'on', 'Deterministic', 'off');
fcn(h, 'TEST_ONLY_receiver', [1370 310 1420 380], {
    'function rc = TEST_ONLY_receiver(t, r)'
    '% TEST-ONLY: scripted receiver. r = [channels(16); failsafe; valid].'
    'rc.t_us = uint64(round(t*1e6));'
    'rc.channels = single(r(1:16));'
    'rc.rssi = uint8(100*(r(18) > 0.5));'
    'rc.failsafe = r(17) > 0.5;'
    'rc.valid = r(18) > 0.5;'
    }, struct('rc', 'Bus: RcInput'), {}, 'rc_period');
fcn(h, 'TEST_ONLY_battery', [1370 400 1420 430], {
    'function batt = TEST_ONLY_battery(t, b)'
    '% TEST-ONLY: scripted battery monitor. b = [voltage_v; valid].'
    'batt.t_us = uint64(round(t*1e6));'
    'batt.voltage_v = single(b(1));'
    'batt.current_a = single(NaN);'
    'batt.valid = b(2) > 0.5;'
    }, struct('batt', 'Bus: BatteryStatus'), {}, '1e-3');
for nm = {'rt_rc_500', 'rt_batt_500', 'rt_demand_500'}
    add_block('simulink/Signal Attributes/Rate Transition', [h '/' nm{1}], ...
        'Position', [1430 360 1450 380], 'OutPortSampleTime', '2e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end
add_block('simulink/Discrete/Unit Delay', [h '/demand_prev'], ...
    'Position', [1700 460 1740 500], 'InitialCondition', '0', 'SampleTime', '1e-3');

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

% The mode logic under test (500 Hz)
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_mode_logic'], ...
    'ModelName', 'fsw_mode_logic', 'Position', [1440 400 1490 560]);

% 500 Hz / 1 kHz -> 50 Hz into the position controller, 50 Hz -> 500 Hz out of it
slow = {'pos_sp', 'vstate', 'mode'};
for k = 1:3
    add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_' slow{k} '_50'], ...
        'Position', [1460 30 + 50*k 1490 50 + 50*k], 'OutPortSampleTime', '0.02', ...
        'Integrity', 'on', 'Deterministic', 'off');
end
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_pos_ctrl'], ...
    'ModelName', 'fsw_pos_ctrl', 'Position', [1500 60 1560 200]);
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_att_sp_500'], ...
    'Position', [1565 80 1580 100], 'OutPortSampleTime', '2e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');

% 1 kHz -> 500 Hz into mode logic and the attitude controller, 500 Hz ->
% 1 kHz out of them
slow = {'vstate'};
for k = 1
    add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_' slow{k} '_500'], ...
        'Position', [1460 230 + 50*k 1490 250 + 50*k], 'OutPortSampleTime', '2e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_attitude_ctrl'], ...
    'ModelName', 'fsw_attitude_ctrl', 'Position', [1590 60 1640 200]);
for nm = {'rt_mode_1k', 'rt_ml_rate_sp_1k'}
    add_block('simulink/Signal Attributes/Rate Transition', [h '/' nm{1}], ...
        'Position', [1610 280 1630 300], 'OutPortSampleTime', '1e-3', ...
        'Integrity', 'on', 'Deterministic', 'off');
end

% Scheduler routing (ICD-003): which level the active mode injects at.
fcn(h, 'route_att_sp', [1570 110 1585 150], {
    'function sp = route_att_sp(pos_ctrl_sp, mode_logic_sp, mode)'
    '% Scheduler: fsw_pos_ctrl''s setpoint while velocity control is on (bit2).'
    'if bitand(mode.flags, uint16(4)) ~= 0'
    '    sp = pos_ctrl_sp;'
    'else'
    '    sp = mode_logic_sp;'
    'end'
    }, struct('pos_ctrl_sp', 'Bus: AttitudeSetpoint', 'mode_logic_sp', 'Bus: AttitudeSetpoint', ...
              'mode', 'Bus: FlightMode', 'sp', 'Bus: AttitudeSetpoint'), {}, '2e-3');
fcn(h, 'route_rate_sp', [1635 110 1645 150], {
    'function sp = route_rate_sp(att_ctrl_sp, mode_logic_sp, mode)'
    '% Scheduler: fsw_attitude_ctrl''s setpoint while attitude control is on (bit1).'
    'if bitand(mode.flags, uint16(2)) ~= 0'
    '    sp = att_ctrl_sp;'
    'else'
    '    sp = mode_logic_sp;'
    'end'
    }, struct('att_ctrl_sp', 'Bus: RateSetpoint', 'mode_logic_sp', 'Bus: RateSetpoint', ...
              'mode', 'Bus: FlightMode', 'sp', 'Bus: RateSetpoint'), {}, '1e-3');
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_rate_sp_1k'], ...
    'Position', [1610 80 1630 100], 'OutPortSampleTime', '1e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_rate_ctrl'], ...
    'ModelName', 'fsw_rate_ctrl', 'Position', [1650 60 1800 280]);
add_block('simulink/Discrete/Unit Delay', [h '/alloc_prev'], ...
    'Position', [1700 400 1740 440], 'InitialCondition', '0', 'SampleTime', '1e-3');

% Allocation, then the actuator delay at the ICD-004 boundary
add_block('simulink/Ports & Subsystems/Model', [h '/fsw_allocation'], ...
    'ModelName', 'fsw_allocation', 'Position', [1900 60 2050 200]);
add_block('simulink/Signal Attributes/Rate Transition', [h '/rt_act'], ...
    'Position', [2150 60 2180 90], 'OutPortSampleTime', '0.25e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Discrete/Delay', [h '/act_delay'], ...
    'Position', [2230 55 2270 95], 'DelayLength', 'act_delay_steps', ...
    'InitialCondition', '0', 'SampleTime', '0.25e-3');

% Outputs, all logged at 1 kHz
outs = {'flight_mode', 'FlightMode', '2e-3'; 'ml_status', 'ModeLogicStatus', '2e-3'
        'ml_pos_sp', 'PositionSetpoint', '2e-3'; 'att_sp', 'AttitudeSetpoint', '2e-3'
        'rate_sp', 'RateSetpoint', '1e-3'
        'vehicle_state', 'VehicleState', '1e-3'; 'est_state', 'VehicleState', '1e-3'
        'truth', 'PlantTruth', '1e-3'
        'demand', 'TorqueThrustDemand', '1e-3'; 'pos_status', 'PosCtrlStatus', '0.02'
        'alloc_status', 'AllocationStatus', '1e-3'
        'actuator_cmd', 'ActuatorCommand', '1e-3'; 'alloc_log', 'AllocLog', '1e-3'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [h '/' outs{k, 1}], ...
        'Position', [2400 140 + 50*k 2430 154 + 50*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}], 'SampleTime', outs{k, 3});
end
add_block('simulink/Sinks/Terminator', [h '/term_rate_status'], 'Position', [1850 250 1870 270]);
add_block('simulink/Sinks/Terminator', [h '/term_att_status'], 'Position', [1650 250 1670 270]);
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
     'clk/1', 'rt_rc_clk/1', 't'
     'rc_in/1', 'rt_rc_pkt/1', 'rc_in'
     'rt_rc_clk/1', 'TEST_ONLY_receiver/1', 't_pkt'
     'rt_rc_pkt/1', 'TEST_ONLY_receiver/2', 'rc_pkt'
     'TEST_ONLY_receiver/1', 'rt_rc_500/1', 'rc'
     'clk/1', 'TEST_ONLY_battery/1', 't'
     'batt_in/1', 'TEST_ONLY_battery/2', 'batt_in'
     'TEST_ONLY_battery/1', 'rt_batt_500/1', 'battery'
     'demand_prev/1', 'rt_demand_500/1', 'demand_prev'
     'rt_rc_500/1', 'fsw_mode_logic/1', 'rc_500'
     'rt_vstate_500/1', 'fsw_mode_logic/2', 'vehicle_state_500'
     'rt_batt_500/1', 'fsw_mode_logic/3', 'battery_500'
     'rt_demand_500/1', 'fsw_mode_logic/4', 'demand_prev_500'
     'fsw_mode_logic/2', 'rt_pos_sp_50/1', 'ml_pos_sp'
     'fsw_mode_logic/5', 'ml_status/1', 'ml_status'
     'fsw_mode_logic/2', 'ml_pos_sp/1', 'ml_pos_sp'
     'fsw_mode_logic/1', 'flight_mode/1', 'flight_mode'
     'fsw_mode_logic/4', 'rt_ml_rate_sp_1k/1', 'ml_rate_sp'
     'fsw_mode_logic/1', 'rt_mode_1k/1', 'flight_mode'
     'rt_vtruth/1', 'state_source/1', 'vehicle_state_truth_1k'
     'fsw_estimator/1', 'state_source/2', 'est_state'
     'fsw_estimator/1', 'est_state/1', 'est_state'
     'state_source/1', 'rt_vstate_50/1', 'vehicle_state'
     'state_source/1', 'rt_vstate_500/1', 'vehicle_state'
     'fsw_mode_logic/1', 'rt_mode_50/1', 'flight_mode'
     'rt_pos_sp_50/1', 'fsw_pos_ctrl/1', 'pos_sp_50'
     'rt_vstate_50/1', 'fsw_pos_ctrl/2', 'vehicle_state_50'
     'rt_mode_50/1', 'fsw_pos_ctrl/3', 'flight_mode_50'
     'fsw_pos_ctrl/1', 'rt_att_sp_500/1', 'att_sp_50'
     'rt_att_sp_500/1', 'route_att_sp/1', 'pos_att_sp_500'
     'fsw_mode_logic/3', 'route_att_sp/2', 'ml_att_sp'
     'fsw_mode_logic/1', 'route_att_sp/3', 'flight_mode'
     'route_att_sp/1', 'fsw_attitude_ctrl/1', 'att_sp'
     'rt_vstate_500/1', 'fsw_attitude_ctrl/2', 'vehicle_state_500'
     'fsw_mode_logic/1', 'fsw_attitude_ctrl/3', 'flight_mode'
     'fsw_attitude_ctrl/1', 'rt_rate_sp_1k/1', 'att_rate_sp'
     'fsw_attitude_ctrl/2', 'term_att_status/1', 'att_status'
     'rt_rate_sp_1k/1', 'route_rate_sp/1', 'att_rate_sp_1k'
     'rt_ml_rate_sp_1k/1', 'route_rate_sp/2', 'ml_rate_sp_1k'
     'rt_mode_1k/1', 'route_rate_sp/3', 'flight_mode_1k'
     'route_rate_sp/1', 'fsw_rate_ctrl/1', 'rate_sp'
     'route_rate_sp/1', 'rate_sp/1', 'rate_sp'
     'state_source/1', 'fsw_rate_ctrl/2', 'vehicle_state'
     'rt_mode_1k/1', 'fsw_rate_ctrl/3', 'flight_mode_1k'
     'alloc_prev/1', 'fsw_rate_ctrl/4', 'alloc_status_prev'
     'fsw_rate_ctrl/1', 'fsw_allocation/1', 'demand'
     'rt_mode_1k/1', 'fsw_allocation/2', 'flight_mode_1k'
     'fsw_rate_ctrl/1', 'demand_prev/1', 'demand'
     'fsw_allocation/1', 'rt_act/1', 'actuator_cmd'
     'rt_act/1', 'act_delay/1', 'actuator_cmd_fast'
     'fsw_allocation/2', 'alloc_prev/1', 'alloc_status'
     'route_att_sp/1', 'att_sp/1', 'att_sp'
     'state_source/1', 'vehicle_state/1', 'vehicle_state'
     'fsw_rate_ctrl/1', 'demand/1', 'demand'
     'fsw_rate_ctrl/2', 'term_rate_status/1', 'rate_status'
     'fsw_pos_ctrl/2', 'pos_status/1', 'pos_status'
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

function fcn(h, name, pos, code, types, params, ts)
if nargin < 7
    ts = '1e-3';
end
blk = [h '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(code, newline);
chart.SampleTime = ts;
for k = fieldnames(types).'
    d = chart.find('-isa', 'Stateflow.Data', 'Name', k{1});
    d.DataType = types.(k{1});
end
for k = 1:numel(params)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
end
