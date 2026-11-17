%BUILD_HARNESS_CLOSED_LOOP Build harness_closed_loop.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%   Rebuild after changing a plant or sensor model: their contents are copied
%   in (ICD-006 wiring rule). The fsw_* models are referenced.
%
%   Top level of the simulation: the FSW/Simulation boundary is the top
%   level of this diagram, and is the line that later becomes the HIL link.
%
%     rc_and_battery -> rc, battery ----------------+
%     plant -> plant_truth, env -> sensors -> ICD-001 -> fsw -> ICD-004 -> plant
%     plant -> vehicle_state_truth (M2 only) -------+
%
%   Two variants, chosen by base workspace variables (closed_loop_params.m):
%     use_truth  at the ICD-002 boundary inside fsw_mil: 1 truth (M2), 0
%                fsw_estimator (M3).
%     fsw_host   the block `fsw`: 1 fsw_mil (the Simulink models), 2 fsw_sil
%                (the Rust flight core, fsw/sil, through custom code that
%                fly_closed_loop.m sets up), 3 fsw_hil (empty for now: same
%                ports, motors off; M6 puts the link to the board behind it).
%
%   fsw_mil is the wiring of fsw/build_mode_logic_harness.m: rate transitions
%   to 1 kHz, fsw_estimator, fsw_mode_logic (500 Hz), fsw_pos_ctrl (50 Hz),
%   fsw_attitude_ctrl (500 Hz), fsw_rate_ctrl (1 kHz), fsw_autotune,
%   fsw_allocation, and the two routing blocks the scheduler does in Rust. Its signals are
%   logged by name (logsout) rather than brought out, so nothing but ICD-004
%   leaves the FSW.
%
%   fsw_autotune's gains are logged, not applied: they are committed at
%   disarm, for the next flight (ICD-003).
%
%   Root inputs (1 kHz): rc_in (18) = [channels(16); failsafe; valid], sampled
%   every rc_period s; batt_in (2) = [voltage_v; valid]. See
%   closed_loop_mission.m. Fly it with fly_closed_loop.m.

mdl = 'harness_closed_loop';
harnessDir = fileparts(mfilename('fullpath'));
modelsDir = fileparts(harnessDir);
fswDir = fullfile(modelsDir, 'fsw');
addpath(modelsDir);
setup_model_paths();
addpath(fswDir);

closed_loop_setup();

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
mdlFile = fullfile(harnessDir, [mdl '.slx']);
if isfile(mdlFile)
    delete(mdlFile);
end
load_system(fullfile(modelsDir, 'plant', 'plant_propulsion.slx'));
load_system(fullfile(modelsDir, 'plant', 'plant_6dof.slx'));
load_system(fullfile(modelsDir, 'plant', 'plant_environment.slx'));
load_system(fullfile(modelsDir, 'sensors', 'sensor_models.slx'));
for m = {'fsw_estimator', 'fsw_rate_ctrl', 'fsw_allocation', 'fsw_attitude_ctrl', ...
         'fsw_pos_ctrl', 'fsw_mode_logic', 'fsw_autotune'}
    load_system(fullfile(fswDir, [m{1} '.slx']));
end

new_system(mdl);
load_system(mdl);

%% Solver, logging, callbacks
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', '0.25e-3', ...
    'StopTime', '60', ...
    'EnableMultiTasking', 'off', ...
    'AlgebraicLoopMsg', 'error', ...
    'SaveTime', 'on', ...
    'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', ...
    'SaveFormat', 'Dataset', ...
    'SignalLogging', 'on', ...
    'SignalLoggingName', 'logsout', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'LimitDataPoints', 'off');

% models/, models/fsw and models/harness on the path, the buses and the
% 'quad_x_7in' parameter set in the base workspace.
set_param(mdl, 'PostLoadFcn', strjoin({
    'harnessDir_ = fileparts(get_param(''harness_closed_loop'', ''FileName''));'
    'addpath(fileparts(harnessDir_)); clear harnessDir_'
    'setup_model_paths();'
    'closed_loop_setup();'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''veh'', ''var''), closed_loop_setup(); end'
    }, newline));

%% Top level
add_block('simulink/Sources/In1', [mdl '/rc_in'], 'Position', [30 80 60 94], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '18');
add_block('simulink/Sources/In1', [mdl '/batt_in'], 'Position', [30 120 60 134], ...
    'SampleTime', '1e-3', 'Interpolate', 'off', 'PortDimensions', '2');
buildRcAndBattery(mdl);
buildPlant(mdl);
addCopy(mdl, 'sensors', 'sensor_models', [600 240 750 400]);
buildFsw(mdl);
outs = {'plant_truth', 'PlantTruth'; 'actuator_cmd', 'ActuatorCommand'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' outs{k, 1}], ...
        'Position', [1300 100 + 60*k 1330 114 + 60*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}]);
end
wire(mdl, {'rc_in/1', 'rc_and_battery/1', 'rc_in'
           'batt_in/1', 'rc_and_battery/2', 'batt_in'
           'plant/1', 'fsw/7', 'vehicle_state_truth'
           'plant/2', 'sensors/1', 'plant_truth'
           'plant/2', 'plant_truth/1', 'plant_truth'
           'plant/3', 'sensors/2', 'env'
           'sensors/1', 'fsw/1', 'imu_raw'
           'sensors/2', 'fsw/2', 'mag_raw'
           'sensors/3', 'fsw/3', 'baro_raw'
           'sensors/4', 'fsw/4', 'gps_raw'
           'rc_and_battery/1', 'fsw/5', 'rc'
           'rc_and_battery/2', 'fsw/6', 'battery'
           'fsw/1', 'plant/1', 'actuator_cmd'
           'fsw/1', 'actuator_cmd/1', 'actuator_cmd'});

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'harness_closed_loop: the whole vehicle in the loop (generated by build_harness_closed_loop.m; edit the script, not the diagram)'
    'The block boundary of fsw is the FSW/Simulation boundary: ICD-001 in, ICD-004 out. vehicle_state_truth is the deliberate M2 exception, used only with use_truth = 1.'
    'Variants: use_truth (ICD-002 switch inside fsw_mil), fsw_host (fsw: 1 MIL, 2 SIL, 3 HIL). Vehicle: closed_loop_params.m, parameters only.'
    'Fly it: r = fly_closed_loop(closed_loop_params(''hex_x_7in''), closed_loop_mission());'
    }, newline));
note.Position = [30 480 900 560];
note.HorizontalAlignment = 'left';

%% Check and save
Simulink.BlockDiagram.arrangeSystem([mdl '/rc_and_battery']);
Simulink.BlockDiagram.arrangeSystem([mdl '/plant']);
Simulink.BlockDiagram.arrangeSystem([mdl '/fsw/fsw_mil']);
Simulink.BlockDiagram.arrangeSystem([mdl '/fsw/fsw_sil']);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s\n', mdlFile);

%% Parts
function buildRcAndBattery(mdl)
% TEST-ONLY receiver and battery monitor: the root vectors -> ICD-001
% messages, the RC at its packet rate.
b = [mdl '/rc_and_battery'];
add_block('simulink/Ports & Subsystems/Subsystem', b, 'Position', [120 70 260 150]);
Simulink.SubSystem.deleteContents(b);
add_block('simulink/Sources/In1', [b '/rc_in'], 'Position', [30 80 60 94]);
add_block('simulink/Sources/In1', [b '/batt_in'], 'Position', [30 160 60 174]);
add_block('simulink/Sources/Digital Clock', [b '/clk'], 'Position', [30 30 60 50], ...
    'SampleTime', '1e-3');
for nm = {'rt_rc_pkt', 'rt_rc_clk'}
    add_block('simulink/Signal Attributes/Rate Transition', [b '/' nm{1}], ...
        'OutPortSampleTime', 'rc_period', 'Integrity', 'on', 'Deterministic', 'off');
end
fcn(b, 'TEST_ONLY_receiver', {
    'function rc = TEST_ONLY_receiver(t, r)'
    '% TEST-ONLY: scripted receiver. r = [channels(16); failsafe; valid].'
    'rc.t_us = uint64(round(t*1e6));'
    'rc.channels = single(r(1:16));'
    'rc.rssi = uint8(100*(r(18) > 0.5));'
    'rc.failsafe = r(17) > 0.5;'
    'rc.valid = r(18) > 0.5;'
    }, struct('rc', 'Bus: RcInput'), {}, 'rc_period');
fcn(b, 'TEST_ONLY_battery', {
    'function batt = TEST_ONLY_battery(t, b)'
    '% TEST-ONLY: scripted battery monitor. b = [voltage_v; valid].'
    'batt.t_us = uint64(round(t*1e6));'
    'batt.voltage_v = single(b(1));'
    'batt.current_a = single(NaN);'
    'batt.valid = b(2) > 0.5;'
    }, struct('batt', 'Bus: BatteryStatus'), {}, '1e-3');
add_block('simulink/Sinks/Out1', [b '/rc'], 'OutDataTypeStr', 'Bus: RcInput');
add_block('simulink/Sinks/Out1', [b '/battery'], 'OutDataTypeStr', 'Bus: BatteryStatus');
wire(b, {'clk/1', 'rt_rc_clk/1', 't'
         'rc_in/1', 'rt_rc_pkt/1', 'rc_in'
         'rt_rc_clk/1', 'TEST_ONLY_receiver/1', 't_pkt'
         'rt_rc_pkt/1', 'TEST_ONLY_receiver/2', 'rc_pkt'
         'TEST_ONLY_receiver/1', 'rc/1', 'rc'
         'clk/1', 'TEST_ONLY_battery/1', 't'
         'batt_in/1', 'TEST_ONLY_battery/2', 'batt_in'
         'TEST_ONLY_battery/1', 'battery/1', 'battery'});
end

function buildPlant(mdl)
% Actuator delay at the ICD-004 boundary, then the plants: copies of the
% models' contents, so feedthrough is checked per block and the loop closes
% through integrators (ICD-006 wiring rule).
b = [mdl '/plant'];
add_block('simulink/Ports & Subsystems/Subsystem', b, 'Position', [600 40 750 180]);
Simulink.SubSystem.deleteContents(b);
add_block('simulink/Sources/In1', [b '/actuator_cmd']);
add_block('simulink/Signal Attributes/Rate Transition', [b '/rt_act'], ...
    'OutPortSampleTime', '0.25e-3', 'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Discrete/Delay', [b '/act_delay'], 'DelayLength', 'act_delay_steps', ...
    'InitialCondition', '0', 'SampleTime', '0.25e-3');
addCopy(b, 'propulsion', 'plant_propulsion', [400 40 550 120]);
addCopy(b, 'body', 'plant_6dof', [650 40 800 200]);
addCopy(b, 'environment', 'plant_environment', [650 300 800 360]);
for nm = {'term_motor', 'term_euler', 'term_turb'}
    add_block('simulink/Sinks/Terminator', [b '/' nm{1}]);
end
add_block('simulink/Sinks/Out1', [b '/vehicle_state_truth'], 'OutDataTypeStr', 'Bus: VehicleState');
add_block('simulink/Sinks/Out1', [b '/plant_truth'], 'OutDataTypeStr', 'Bus: PlantTruth');
add_block('simulink/Sinks/Out1', [b '/env'], 'OutDataTypeStr', 'Bus: EnvState');
wire(b, {'actuator_cmd/1', 'rt_act/1', 'actuator_cmd'
         'rt_act/1', 'act_delay/1', 'actuator_cmd_fast'
         'act_delay/1', 'propulsion/1', 'actuator_cmd_delayed'
         'environment/1', 'propulsion/2', 'env'
         'environment/1', 'body/2', 'env'
         'environment/1', 'env/1', 'env'
         'environment/2', 'term_turb/1', 'turb_b'
         'propulsion/1', 'body/1', 'wrench'
         'propulsion/2', 'term_motor/1', 'motor_state'
         'body/1', 'vehicle_state_truth/1', 'vehicle_state_truth'
         'body/2', 'plant_truth/1', 'plant_truth'
         'body/3', 'term_euler/1', 'euler_deg'
         'body/4', 'environment/1', 'kin_state'});
end

function buildFsw(mdl)
% The FSW variant: MIL, SIL and HIL choices with the same ports.
ports = {'imu', 'mag', 'baro', 'gps', 'rc', 'battery', 'vehicle_state_truth'};
b = [mdl '/fsw'];
add_block('simulink/Ports & Subsystems/Variant Subsystem', b, 'Position', [900 60 1100 280]);
Simulink.SubSystem.deleteContents(b);
for k = 1:numel(ports)
    add_block('simulink/Sources/In1', [b '/' ports{k}], 'Position', [30 30 + 40*k 60 44 + 40*k]);
end
add_block('simulink/Sinks/Out1', [b '/actuator_cmd'], 'Position', [500 90 530 104]);
buildFswMil(b, ports);
buildFswSil(b, ports);
buildFswStub(b, 'fsw_hil', ports, 'fsw_host == 3', ...
    'HIL: the link to the H723 goes here (M6). Motors off until then.');
end

function s = variantChoice(b, name, ports, cond, pos)
s = [b '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos, 'VariantControl', cond);
Simulink.SubSystem.deleteContents(s);
for k = 1:numel(ports)
    add_block('simulink/Sources/In1', [s '/' ports{k}], 'Position', [30 30 + 40*k 60 44 + 40*k]);
end
add_block('simulink/Sinks/Out1', [s '/actuator_cmd'], 'OutDataTypeStr', 'Bus: ActuatorCommand');
end

function buildFswStub(b, name, ports, cond, text)
s = variantChoice(b, name, ports, cond, [250 200 + 120*strcmp(name, 'fsw_hil') 400 300 + 120*strcmp(name, 'fsw_hil')]);
for k = 1:numel(ports)
    add_block('simulink/Sinks/Terminator', sprintf('%s/term%d', s, k), ...
        'Position', [120 30 + 40*k 140 44 + 40*k]);
    add_line(s, [ports{k} '/1'], sprintf('term%d/1', k));
end
add_block('simulink/Sources/Constant', [s '/motors_off'], 'Position', [200 80 260 110], ...
    'Value', '0', 'OutDataTypeStr', 'Bus: ActuatorCommand', 'SampleTime', '1e-3');
add_line(s, 'motors_off/1', 'actuator_cmd/1');
note = Simulink.Annotation(s, text);
note.Position = [200 150 600 190];
end

function buildFswSil(b, ports)
% The Rust flight core (fsw/sil, libfc_sil.a) in lockstep with the plant:
% one fc_sil_step per 1 ms. Inputs reach it at 1 kHz as in fsw_mil; the
% core's mode logic samples RC and battery on its own 500 Hz steps, as
% fsw_mil's rt_rc_500/rt_batt_500 do (those are kept here for the log only:
% a second rate transition back to 1 kHz would delay the RC by a step). The custom code (header,
% glue source, library, start/terminate calls) is set by fly_closed_loop.m
% only when fsw_host == 2, so MIL runs never need the Rust library.
s = variantChoice(b, 'fsw_sil', ports, 'fsw_host == 2', [250 200 400 300]);
for nm = {'rt_imu', 'rt_mag', 'rt_baro', 'rt_gps', 'rt_rc_1k', 'rt_batt_1k'}
    rateTransition(s, nm{1}, '1e-3');
end
for nm = {'rt_rc_500', 'rt_batt_500'}
    rateTransition(s, nm{1}, '2e-3');
end
for nm = {'term_vtruth', 'term_rc_500', 'term_batt_500'}
    add_block('simulink/Sinks/Terminator', [s '/' nm{1}]);
end
fcn(s, 'fc_sil', {
    'function [cmd, fm] = fc_sil(imu, mag, baro, gps, rc, battery)'
    '% One step of the Rust flight core (fsw/sil) through models/harness/sil/'
    '% fc_sil_sim.c. Arrays in the CSV vector column order (fc_sil.h).'
    'a_imu = [double(imu.t_us); double(imu.gyro_b(:)); double(imu.accel_b(:))'
    '         double(imu.gyro_raw_b(:)); double(imu.temp_c); double(imu.clip_count)'
    '         double(imu.valid); double(imu.instance)];'
    'a_mag = [double(mag.t_us); double(mag.field_b(:)); double(mag.valid); double(mag.instance)];'
    'a_baro = [double(baro.t_us); double(baro.pressure_pa); double(baro.temp_c); double(baro.valid)];'
    'a_gps = [double(gps.t_us); gps.lat_rad; gps.lon_rad; double(gps.alt_m); double(gps.vel_n(:))'
    '         double(gps.h_acc_m); double(gps.v_acc_m); double(gps.s_acc_mps); double(gps.num_sats)'
    '         double(gps.fix_type); double(gps.valid); 0; 0; 0];'
    'a_rc = [double(rc.t_us); double(rc.channels(:)); double(rc.rssi); double(rc.failsafe); double(rc.valid)];'
    'a_batt = [double(battery.t_us); double(battery.voltage_v); double(battery.current_a); double(battery.valid)];'
    'a_cmd = zeros(11, 1);'
    'a_mode = zeros(5, 1);'
    'ret = int32(0);'
    'ret = coder.ceval(''fc_sil_sim_step'', coder.rref(a_imu), coder.rref(a_mag), coder.rref(a_baro), ...'
    '    coder.rref(a_gps), coder.rref(a_rc), coder.rref(a_batt), coder.wref(a_cmd), coder.wref(a_mode));'
    'if ret ~= 0'
    '    error(''fc_sil: no Rust core (FC_SIL_PARAMS unset or its file failed to load: see stderr)'');'
    'end'
    'cmd.t_us = uint64(a_cmd(1));'
    'cmd.motor = single(a_cmd(2:9));'
    'cmd.num_motors = uint8(a_cmd(10));'
    'cmd.armed = a_cmd(11) ~= 0;'
    'fm.t_us = uint64(a_mode(1));'
    'fm.mode = uint8(a_mode(2));'
    'fm.armed = a_mode(3) ~= 0;'
    'fm.flags = uint16(a_mode(4));'
    'fm.failsafe_reason = uint8(a_mode(5));'
    }, struct('imu', 'Bus: ImuSample', 'mag', 'Bus: MagSample', 'baro', 'Bus: BaroSample', ...
              'gps', 'Bus: GpsFix', 'rc', 'Bus: RcInput', 'battery', 'Bus: BatteryStatus', ...
              'cmd', 'Bus: ActuatorCommand', 'fm', 'Bus: FlightMode'), {}, '1e-3');
add_block('simulink/Sinks/Terminator', [s '/term_fm']);
wire(s, {'imu/1', 'rt_imu/1', 'imu_raw'
         'mag/1', 'rt_mag/1', 'mag_raw'
         'baro/1', 'rt_baro/1', 'baro_raw'
         'gps/1', 'rt_gps/1', 'gps_raw'
         'rc/1', 'rt_rc_500/1', 'rc'
         'battery/1', 'rt_batt_500/1', 'battery'
         'rc/1', 'rt_rc_1k/1', 'rc'
         'battery/1', 'rt_batt_1k/1', 'battery'
         'rt_rc_500/1', 'term_rc_500/1', 'rc_500'
         'rt_batt_500/1', 'term_batt_500/1', 'battery_500'
         'vehicle_state_truth/1', 'term_vtruth/1', 'vehicle_state_truth'
         'rt_imu/1', 'fc_sil/1', 'imu_1k'
         'rt_mag/1', 'fc_sil/2', 'mag_1k'
         'rt_baro/1', 'fc_sil/3', 'baro_1k'
         'rt_gps/1', 'fc_sil/4', 'gps_1k'
         'rt_rc_1k/1', 'fc_sil/5', 'rc_1k'
         'rt_batt_1k/1', 'fc_sil/6', 'battery_1k'
         'fc_sil/1', 'actuator_cmd/1', 'actuator_cmd'
         'fc_sil/2', 'term_fm/1', 'flight_mode'});
% Logged under the fsw_mil names, so fly_closed_loop reads both the same way.
logged = {'fc_sil/2', 'flight_mode'; 'rt_imu/1', 'imu_1k'; 'rt_mag/1', 'mag_1k'
          'rt_baro/1', 'baro_1k'; 'rt_gps/1', 'gps_1k'; 'rt_rc_500/1', 'rc_500'
          'rt_batt_500/1', 'battery_500'};
logSignals(s, logged);
end

function logSignals(s, logged)
% Log block/port outputs by name (logsout).
for k = 1:size(logged, 1)
    parts = split(logged{k, 1}, '/');
    ph = get_param([s '/' parts{1}], 'PortHandles');
    p = ph.Outport(str2double(parts{2}));
    set_param(p, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
        'DataLoggingName', logged{k, 2});
end
end

function buildFswMil(b, ports)
% The Simulink flight software (build_mode_logic_harness.m's FSW blocks).
s = variantChoice(b, 'fsw_mil', ports, 'fsw_host == 1', [250 40 400 180]);

% Rate transitions to the FSW's rates (the scheduler's queues in Rust)
names = {'imu', 'mag', 'baro', 'gps'};
for k = 1:4
    rateTransition(s, ['rt_' names{k}], '1e-3');
end
rateTransition(s, 'rt_vtruth', '1e-3');
for nm = {'rt_rc_500', 'rt_batt_500', 'rt_demand_500', 'rt_vstate_500'}
    rateTransition(s, nm{1}, '2e-3');
end
for nm = {'rt_pos_sp_50', 'rt_vstate_50', 'rt_mode_50'}
    rateTransition(s, nm{1}, '0.02');
end
rateTransition(s, 'rt_att_sp_500', '2e-3');
for nm = {'rt_mode_1k', 'rt_ml_rate_sp_1k', 'rt_rate_sp_1k', 'rt_ml_status_1k'}
    rateTransition(s, nm{1}, '1e-3');
end
for nm = {'demand_prev', 'alloc_prev', 'alloc_log_prev'}
    add_block('simulink/Discrete/Unit Delay', [s '/' nm{1}], ...
        'InitialCondition', '0', 'SampleTime', '1e-3');
end

% ICD-002 boundary: truth (M2) or estimate (M3) into the controllers
buildStateSource(s);

% The flight software
for m = {'fsw_estimator', 'fsw_mode_logic', 'fsw_pos_ctrl', 'fsw_attitude_ctrl', ...
         'fsw_rate_ctrl', 'fsw_autotune', 'fsw_allocation'}
    add_block('simulink/Ports & Subsystems/Model', [s '/' m{1}], 'ModelName', m{1});
end

% Scheduler routing (ICD-003): which level the active mode injects at.
fcn(s, 'route_att_sp', {
    'function sp = route_att_sp(pos_ctrl_sp, mode_logic_sp, mode)'
    '% Scheduler: fsw_pos_ctrl''s setpoint while velocity control is on (bit2).'
    'if bitand(mode.flags, uint16(4)) ~= 0'
    '    sp = pos_ctrl_sp;'
    'else'
    '    sp = mode_logic_sp;'
    'end'
    }, struct('pos_ctrl_sp', 'Bus: AttitudeSetpoint', 'mode_logic_sp', 'Bus: AttitudeSetpoint', ...
              'mode', 'Bus: FlightMode', 'sp', 'Bus: AttitudeSetpoint'), {}, '2e-3');
fcn(s, 'route_rate_sp', {
    'function sp = route_rate_sp(att_ctrl_sp, mode_logic_sp, mode)'
    '% Scheduler: fsw_attitude_ctrl''s setpoint while attitude control is on (bit1).'
    'if bitand(mode.flags, uint16(2)) ~= 0'
    '    sp = att_ctrl_sp;'
    'else'
    '    sp = mode_logic_sp;'
    'end'
    }, struct('att_ctrl_sp', 'Bus: RateSetpoint', 'mode_logic_sp', 'Bus: RateSetpoint', ...
              'mode', 'Bus: FlightMode', 'sp', 'Bus: RateSetpoint'), {}, '1e-3');

for nm = {'term_rate_status', 'term_att_status', 'term_home', 'term_at_gains', 'term_at_status'}
    add_block('simulink/Sinks/Terminator', [s '/' nm{1}]);
end

wire(s, {'imu/1', 'rt_imu/1', 'imu_raw'
         'mag/1', 'rt_mag/1', 'mag_raw'
         'baro/1', 'rt_baro/1', 'baro_raw'
         'gps/1', 'rt_gps/1', 'gps_raw'
         'rt_imu/1', 'fsw_estimator/1', 'imu'
         'rt_mag/1', 'fsw_estimator/2', 'mag'
         'rt_baro/1', 'fsw_estimator/3', 'baro'
         'rt_gps/1', 'fsw_estimator/4', 'gps'
         'fsw_estimator/2', 'term_home/1', 'home_position'
         'rc/1', 'rt_rc_500/1', 'rc'
         'battery/1', 'rt_batt_500/1', 'battery'
         'vehicle_state_truth/1', 'rt_vtruth/1', 'vehicle_state_truth'
         'demand_prev/1', 'rt_demand_500/1', 'demand_prev'
         'rt_rc_500/1', 'fsw_mode_logic/1', 'rc_500'
         'rt_vstate_500/1', 'fsw_mode_logic/2', 'vehicle_state_500'
         'rt_batt_500/1', 'fsw_mode_logic/3', 'battery_500'
         'rt_demand_500/1', 'fsw_mode_logic/4', 'demand_prev_500'
         'fsw_mode_logic/2', 'rt_pos_sp_50/1', 'ml_pos_sp'
         'fsw_mode_logic/4', 'rt_ml_rate_sp_1k/1', 'ml_rate_sp'
         'fsw_mode_logic/1', 'rt_mode_1k/1', 'flight_mode'
         'fsw_mode_logic/1', 'rt_mode_50/1', 'flight_mode'
         'fsw_mode_logic/5', 'rt_ml_status_1k/1', 'ml_status'
         'rt_vtruth/1', 'state_source/1', 'vehicle_state_truth_1k'
         'fsw_estimator/1', 'state_source/2', 'est_state'
         'state_source/1', 'rt_vstate_50/1', 'vehicle_state'
         'state_source/1', 'rt_vstate_500/1', 'vehicle_state'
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
         'state_source/1', 'fsw_rate_ctrl/2', 'vehicle_state'
         'rt_mode_1k/1', 'fsw_rate_ctrl/3', 'flight_mode_1k'
         'alloc_prev/1', 'fsw_rate_ctrl/4', 'alloc_status_prev'
         'fsw_rate_ctrl/1', 'fsw_autotune/1', 'demand'
         'state_source/1', 'fsw_autotune/2', 'vehicle_state'
         'rt_mode_1k/1', 'fsw_autotune/3', 'flight_mode_1k'
         'rt_ml_status_1k/1', 'fsw_autotune/4', 'ml_status_1k'
         'alloc_log_prev/1', 'fsw_autotune/5', 'alloc_log_prev'
         'fsw_autotune/1', 'fsw_allocation/1', 'demand_out'
         'fsw_autotune/2', 'term_at_gains/1', 'at_gains'
         'fsw_autotune/3', 'term_at_status/1', 'at_status'
         'rt_mode_1k/1', 'fsw_allocation/2', 'flight_mode_1k'
         'fsw_rate_ctrl/1', 'demand_prev/1', 'demand'
         'fsw_allocation/1', 'actuator_cmd/1', 'actuator_cmd'
         'fsw_allocation/2', 'alloc_prev/1', 'alloc_status'
         'fsw_allocation/3', 'alloc_log_prev/1', 'alloc_log'
         'fsw_rate_ctrl/2', 'term_rate_status/1', 'rate_status'});

% Signals logged by name (logsout): block/port -> name
logged = {'fsw_mode_logic/1', 'flight_mode'; 'fsw_mode_logic/2', 'ml_pos_sp'
          'fsw_mode_logic/5', 'ml_status'; 'route_att_sp/1', 'att_sp'
          'route_rate_sp/1', 'rate_sp'; 'fsw_estimator/1', 'est_state'
          'state_source/1', 'vehicle_state'; 'fsw_pos_ctrl/2', 'pos_status'
          'fsw_autotune/1', 'demand'; 'fsw_autotune/2', 'at_gains'
          'fsw_autotune/3', 'at_status'; 'fsw_allocation/2', 'alloc_status'
          'fsw_allocation/3', 'alloc_log'; 'rt_imu/1', 'imu_1k'
          'rt_mag/1', 'mag_1k'; 'rt_baro/1', 'baro_1k'; 'rt_gps/1', 'gps_1k'
          'rt_rc_500/1', 'rc_500'; 'rt_batt_500/1', 'battery_500'};
logSignals(s, logged);
end

function buildStateSource(s)
% A variant subsystem, not a Variant Source: both inputs stay active, so no
% variant condition reaches the FSW's ports.
b = [s '/state_source'];
add_block('simulink/Ports & Subsystems/Variant Subsystem', b);
Simulink.SubSystem.deleteContents(b);
in = {'truth', 'estimate'};
for k = 1:2
    add_block('simulink/Sources/In1', [b '/' in{k}], 'Position', [30 30 + 40*k 60 44 + 40*k]);
end
add_block('simulink/Sinks/Out1', [b '/vehicle_state'], 'Position', [400 70 430 84]);
conds = {'use_truth == 1', 'use_truth == 0'};
for k = 1:2
    c = [b '/use_' in{k}];
    add_block('simulink/Ports & Subsystems/Subsystem', c, ...
        'Position', [150 40 + 100*k 300 110 + 100*k], 'VariantControl', conds{k});
    Simulink.SubSystem.deleteContents(c);
    for j = 1:2
        add_block('simulink/Sources/In1', [c '/' in{j}], 'Position', [30 30 + 40*j 60 44 + 40*j]);
    end
    add_block('simulink/Sinks/Out1', [c '/vehicle_state'], 'Position', [200 70 230 84], ...
        'OutDataTypeStr', 'Bus: VehicleState');
    add_block('simulink/Sinks/Terminator', [c '/term'], 'Position', [120 110 140 130]);
    add_line(c, [in{k} '/1'], 'vehicle_state/1');
    add_line(c, [in{3 - k} '/1'], 'term/1');
end
end

function rateTransition(s, name, ts)
add_block('simulink/Signal Attributes/Rate Transition', [s '/' name], ...
    'OutPortSampleTime', ts, 'Integrity', 'on', 'Deterministic', 'off');
end

function wire(sys, w)
% Lines from a [source, destination, signal name] table.
for k = 1:size(w, 1)
    l = add_line(sys, w{k, 1}, w{k, 2}, 'autorouting', 'smart');
    set_param(l, 'Name', w{k, 3});
end
end

function addCopy(h, name, mdl, pos)
% Subsystem holding a copy of model mdl's contents (same ports, same order).
blk = [h '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', blk, 'Position', pos);
Simulink.SubSystem.deleteContents(blk);
Simulink.BlockDiagram.copyContentsToSubsystem(mdl, blk);
end

function fcn(h, name, code, types, params, ts)
blk = [h '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk);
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
