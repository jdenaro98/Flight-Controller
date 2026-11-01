%BUILD_PLANT_6DOF Build plant_6dof.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   Conventions (ICD-000): NED nav frame N, FRD body frame B, q_nb rotates
%   body->NED, Hamilton, scalar first. 13 continuous states live in four
%   visible Integrator blocks at the top level; MATLAB Function blocks only
%   do algebra (no states, no persistent variables).

mdl = 'plant_6dof';
plantDir = fileparts(mfilename('fullpath'));
addpath(fileparts(plantDir));
setup_model_paths();

define_buses();
assignin('base', 'veh', plant_params());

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

% The model needs models/common, models/lib/quat and this folder on the path,
% the bus objects, and `veh` in the base workspace. Load them when the model opens,
% and again before each run in case the workspace was cleared.
set_param(mdl, 'PostLoadFcn', strjoin({
    'addpath(fileparts(fileparts(get_param(''plant_6dof'', ''FileName''))));'
    'setup_model_paths();'
    'define_buses();'
    'veh = plant_params();'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''VehicleState'', ''var''), define_buses(); end'
    'if ~exist(''veh'', ''var''), veh = plant_params(); end'
    }, newline));

%% Root inports
add_block('simulink/Sources/In1', [mdl '/wrench'], ...
    'Position', [30 113 60 127], 'OutDataTypeStr', 'Bus: BodyWrench');
add_block('simulink/Sources/In1', [mdl '/env'], ...
    'Position', [30 333 60 347], 'OutDataTypeStr', 'Bus: EnvState');
add_block('simulink/Sources/Clock', [mdl '/clock'], ...
    'Position', [30 560 60 590]);

%% Algebra: forces and moments
addFcn(mdl, 'aero_drag', [260 30 420 110], {
    'function F_drag_b = aero_drag(q_nb, vel_n, env, veh)'
    '% Quadratic drag on the air-relative velocity, per body axis, scaled by'
    '% air density (drag_coeff is the sea-level value at veh.rho_ref).'
    'R_NB = quat_to_dcm(q_nb);'
    'v_rel_b = R_NB.'' * (vel_n - env.wind_n);'
    'F_drag_b = -(env.rho/veh.rho_ref) * veh.drag_coeff .* v_rel_b .* abs(v_rel_b);'
    }, struct('env', 'Bus: EnvState'));

addFcn(mdl, 'ground_contact', [260 170 420 290], {
    'function [F_contact_n, M_contact_b, on_ground] = ground_contact(pos_n, vel_n, omega_b, veh)'
    '% Ground plane at z_n = 0 (z down): penetration d = pos_n(3) when > 0.'
    '% Normal force is a one-sided spring-damper (it can push, never pull).'
    '% While in contact, horizontal velocity and body rates are damped so the'
    '% vehicle comes to rest instead of sliding or spinning on the ground.'
    'd = pos_n(3);'
    'on_ground = d > 0;'
    'F_contact_n = zeros(3, 1);'
    'M_contact_b = zeros(3, 1);'
    'if on_ground'
    '    F_contact_n(1:2) = -veh.contact.c_horiz * vel_n(1:2);'
    '    F_contact_n(3) = -max(0, veh.contact.k*d + veh.contact.c*vel_n(3));'
    '    M_contact_b = -veh.contact.c_ang .* omega_b;'
    'end'
    }, struct());

%% Algebra: state derivatives
addFcn(mdl, 'translational_dynamics', [520 30 700 150], {
    'function vdot_n = translational_dynamics(q_nb, wrench, F_drag_b, F_contact_n, env, veh)'
    '% Newton in NED: body-fixed forces rotated to N, plus contact and gravity.'
    'R_NB = quat_to_dcm(q_nb);'
    'vdot_n = (R_NB*(wrench.force_b + F_drag_b) + F_contact_n)/veh.mass + env.g_n;'
    }, struct('wrench', 'Bus: BodyWrench', 'env', 'Bus: EnvState'));

addFcn(mdl, 'rotational_dynamics', [520 230 700 310], {
    'function omegadot_b = rotational_dynamics(omega_b, wrench, M_contact_b, veh)'
    '% Euler''s equation in the body frame.'
    'J = veh.inertia;'
    'M_b = wrench.moment_b + M_contact_b;'
    'omegadot_b = J \ (M_b - cross(omega_b, J*omega_b));'
    }, struct('wrench', 'Bus: BodyWrench'));

addFcn(mdl, 'quaternion_kinematics', [520 380 700 440], {
    'function qdot_nb = quaternion_kinematics(q_nb, omega_b, veh)'
    '% qdot = 1/2 q (x) [0; omega_b], plus a term that pulls |q| back to 1.'
    'qdot_nb = 0.5*quat_mul(q_nb, [0; omega_b]) ...'
    '    + veh.quat_norm_gain*(1 - q_nb.''*q_nb)*q_nb;'
    }, struct());

%% States: four visible integrators (3 + 3 + 4 + 3 = 13)
add_block('simulink/Continuous/Integrator', [mdl '/int_vel_n'], ...
    'Position', [790 72 830 108], 'InitialCondition', 'veh.vel0_n');
add_block('simulink/Continuous/Integrator', [mdl '/int_pos_n'], ...
    'Position', [880 72 920 108], 'InitialCondition', 'veh.pos0_n');
add_block('simulink/Continuous/Integrator', [mdl '/int_omega_b'], ...
    'Position', [790 252 830 288], 'InitialCondition', 'veh.omega0_b');
add_block('simulink/Continuous/Integrator', [mdl '/int_q_nb'], ...
    'Position', [790 392 830 428], 'InitialCondition', 'veh.q0_nb');

%% Algebra: outputs
addFcn(mdl, 'pack_outputs', [1020 100 1200 460], {
    'function [vehicle_state, plant_truth, euler_deg] = pack_outputs(t, pos_n, vel_n, q_nb, omega_b, vdot_n, omegadot_b, on_ground, env)'
    '% Truth VehicleState (ICD-002, single like the estimator''s, so the'
    '% truth/estimate switch in a harness is a plain switch), PlantTruth'
    '% (ICD-006, double), and Euler angles in degrees for display only.'
    'R_NB = quat_to_dcm(q_nb);'
    'specific_force_b = R_NB.'' * (vdot_n - env.g_n);'
    ''
    'vehicle_state.t_us = uint64(t*1e6);'
    'vehicle_state.q_nb = single(q_nb);'
    'vehicle_state.rate_b = single(omega_b);'
    'vehicle_state.ang_accel_b = single(omegadot_b);'
    'vehicle_state.accel_n = single(vdot_n);'
    'vehicle_state.vel_n = single(vel_n);'
    'vehicle_state.pos_n = single(pos_n);'
    'vehicle_state.gyro_bias_b = single(zeros(3, 1));'
    'vehicle_state.att_valid = true;'
    'vehicle_state.vel_valid = true;'
    'vehicle_state.pos_valid = true;'
    'vehicle_state.alt_valid = true;'
    'vehicle_state.att_std_rad = single(0);'
    'vehicle_state.pos_std_m = single(zeros(3, 1));'
    'vehicle_state.on_ground = on_ground;'
    ''
    'plant_truth.t_s = t;'
    'plant_truth.specific_force_b = specific_force_b;'
    'plant_truth.rate_b = omega_b;'
    'plant_truth.ang_accel_b = omegadot_b;'
    'plant_truth.q_nb = q_nb;'
    'plant_truth.pos_n = pos_n;'
    'plant_truth.vel_n = vel_n;'
    'plant_truth.on_ground = on_ground;'
    ''
    'euler_deg = dcm_to_euler(R_NB) * (180/pi);'
    }, struct('env', 'Bus: EnvState', ...
              'vehicle_state', 'Bus: VehicleState', ...
              'plant_truth', 'Bus: PlantTruth'));

%% Root outports
add_block('simulink/Sinks/Out1', [mdl '/vehicle_state'], ...
    'Position', [1290 153 1320 167], 'OutDataTypeStr', 'Bus: VehicleState');
add_block('simulink/Sinks/Out1', [mdl '/plant_truth'], ...
    'Position', [1290 273 1320 287], 'OutDataTypeStr', 'Bus: PlantTruth');
add_block('simulink/Sinks/Out1', [mdl '/euler_deg'], ...
    'Position', [1290 393 1320 407]);

% Kinematic states straight from the integrators, with no algebra between, so
% this port has no direct feedthrough from wrench or env. plant_environment
% reads this instead of plant_truth, which would loop through env.
add_block('simulink/Signal Routing/Bus Creator', [mdl '/pack_kin_state'], ...
    'Position', [1020 520 1030 600], 'Inputs', '4', ...
    'OutDataTypeStr', 'Bus: KinematicState', 'NonVirtualBus', 'on');
add_block('simulink/Sinks/Out1', [mdl '/kin_state'], ...
    'Position', [1290 553 1320 567], 'OutDataTypeStr', 'Bus: KinematicState');

%% Wiring
% State outputs, named once at the source so every branch carries the name.
wire(mdl, 'int_q_nb/1', {'aero_drag/1', 'translational_dynamics/1', ...
    'quaternion_kinematics/1', 'pack_outputs/4', 'pack_kin_state/3'}, 'q_nb');
wire(mdl, 'int_vel_n/1', {'int_pos_n/1', 'aero_drag/2', ...
    'ground_contact/2', 'pack_outputs/3', 'pack_kin_state/2'}, 'vel_n');
wire(mdl, 'int_pos_n/1', {'ground_contact/1', 'pack_outputs/2', ...
    'pack_kin_state/1'}, 'pos_n');
wire(mdl, 'int_omega_b/1', {'ground_contact/3', 'rotational_dynamics/1', ...
    'quaternion_kinematics/2', 'pack_outputs/5', 'pack_kin_state/4'}, 'omega_b');

% Inputs
wire(mdl, 'wrench/1', {'translational_dynamics/2', 'rotational_dynamics/2'}, 'wrench');
wire(mdl, 'env/1', {'aero_drag/3', 'translational_dynamics/5', 'pack_outputs/9'}, 'env');
wire(mdl, 'clock/1', {'pack_outputs/1'}, 't');

% Forces and moments
wire(mdl, 'aero_drag/1', {'translational_dynamics/3'}, 'F_drag_b');
wire(mdl, 'ground_contact/1', {'translational_dynamics/4'}, 'F_contact_n');
wire(mdl, 'ground_contact/2', {'rotational_dynamics/3'}, 'M_contact_b');
wire(mdl, 'ground_contact/3', {'pack_outputs/8'}, 'on_ground');

% Derivatives into the integrators, and into the outputs
wire(mdl, 'translational_dynamics/1', {'int_vel_n/1', 'pack_outputs/6'}, 'vdot_n');
wire(mdl, 'rotational_dynamics/1', {'int_omega_b/1', 'pack_outputs/7'}, 'omegadot_b');
wire(mdl, 'quaternion_kinematics/1', {'int_q_nb/1'}, 'qdot_nb');

% Outputs
wire(mdl, 'pack_outputs/1', {'vehicle_state/1'}, 'vehicle_state');
wire(mdl, 'pack_outputs/2', {'plant_truth/1'}, 'plant_truth');
wire(mdl, 'pack_outputs/3', {'euler_deg/1'}, 'euler_deg');
wire(mdl, 'pack_kin_state/1', {'kin_state/1'}, 'kin_state');

%% Signal logging on the key internal signals (root outputs are saved in yout)
logged = {'int_pos_n', 'int_vel_n', 'int_q_nb', 'int_omega_b', ...
    'aero_drag', 'translational_dynamics', 'rotational_dynamics'};
for k = 1:numel(logged)
    ph = get_param([mdl '/' logged{k}], 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on');
end
ph = get_param([mdl '/ground_contact'], 'PortHandles');
for k = 1:numel(ph.Outport)
    set_param(ph.Outport(k), 'DataLogging', 'on');
end

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'plant_6dof: rigid-body 6-DOF plant (generated by build_plant_6dof.m; edit the script, not the diagram)'
    'Frames: NED nav (z down), FRD body. q_nb rotates body->NED, Hamilton, scalar first. Ground plane at z_n = 0.'
    'States: int_pos_n, int_vel_n, int_q_nb, int_omega_b (13 total). MATLAB Function blocks are algebra only.'
    'kin_state comes straight from the integrators (no feedthrough from wrench/env): plant_environment reads it.'
    'Parameters: base-workspace struct veh (plant_params.m). Buses: models/common/define_buses.m. Solver: ode4, 0.25 ms.'
    }, newline));
note.Position = [30 640 900 740];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s\n', mdlFile);

%% Local functions
function addFcn(mdl, name, pos, codeLines, dataTypes)
% Add a MATLAB Function block, set its code, make `veh` a parameter (not a
% port), and set the bus types listed in dataTypes (name -> type string).
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(codeLines, newline);
veh = chart.find('-isa', 'Stateflow.Data', 'Name', 'veh');
if ~isempty(veh)
    veh.Scope = 'Parameter';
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
