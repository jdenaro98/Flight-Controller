%BUILD_PLANT_ENVIRONMENT Build plant_environment.slx from scratch.
%   Run this script from anywhere. It recreates the model in this folder with
%   add_block/add_line/set_param so every block and connection is readable
%   here, and any edit is made by changing this file and running it again.
%
%   KinematicState (pos_n, vel_n, q_nb) -> EnvState (ICD-006): constant gravity,
%   ISA troposphere at the vehicle's altitude, constant magnetic field, and
%   wind = constant mean + optional Dryden turbulence. The 5 turbulence filter
%   states live in one visible Integrator; MATLAB Function blocks only do
%   algebra.

mdl = 'plant_environment';
plantDir = fileparts(mfilename('fullpath'));
addpath(fileparts(plantDir));
setup_model_paths();

define_buses();
assignin('base', 'envp', environment_params());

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

% The model needs models/common and this folder on the path, the bus
% objects, and `envp` in the base workspace. Load them when the model opens,
% and again before each run in case the workspace was cleared.
set_param(mdl, 'PostLoadFcn', strjoin({
    'addpath(fileparts(fileparts(get_param(''plant_environment'', ''FileName''))));'
    'setup_model_paths();'
    'define_buses();'
    'envp = environment_params();'
    }, newline));
set_param(mdl, 'InitFcn', strjoin({
    'if ~exist(''EnvState'', ''var''), define_buses(); end'
    'if ~exist(''envp'', ''var''), envp = environment_params(); end'
    }, newline));

%% Root inport
% plant_6dof's kin_state port (integrator outputs only), not plant_truth: that
% one feeds through from env, so reading it would close an algebraic loop.
add_block('simulink/Sources/In1', [mdl '/kin_state'], ...
    'Position', [30 153 60 167], 'OutDataTypeStr', 'Bus: KinematicState');

%% Algebra: atmosphere
addFcn(mdl, 'atmosphere', [150 30 310 110], {
    'function [rho, pressure_pa, temp_k] = atmosphere(kin, envp)'
    '% ISA troposphere at the vehicle''s altitude above mean sea level (pos_n is'
    '% relative to home, z down).'
    'h = envp.home.alt_msl_m - kin.pos_n(3);'
    'temp_k = envp.isa.T0 - envp.isa.lapse*h;'
    'pressure_pa = envp.isa.P0 * (temp_k/envp.isa.T0)^(envp.g/(envp.isa.lapse*envp.isa.R));'
    'rho = pressure_pa / (envp.isa.R*temp_k);'
    }, struct('kin', 'Bus: KinematicState'));

%% Turbulence: white noise -> Dryden shaping filters (states in int_turb)
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/white_noise'], ...
    'Position', [150 250 190 290], 'Cov', '[1 1 1]', ...
    'Ts', 'envp.turb.noise_ts', 'seed', 'envp.turb.seed');

addFcn(mdl, 'dryden_turbulence', [370 160 550 300], {
    'function [xdot, turb_b] = dryden_turbulence(x, noise, kin, envp)'
    '% Dryden turbulence, MIL-F-8785C low-altitude model, converted to SI.'
    '% Inputs are unit-intensity white noise. With T = L/V:'
    '%   u: sigma_u*sqrt(2T)/(1 + T s)               (x(1))'
    '%   v: sigma_v*sqrt(T)*(1 + sqrt(3) T s)/(1 + T s)^2   (x(2:3))'
    '%   w: same as v with L_w, sigma_w               (x(4:5))'
    '% Scale lengths and the sigma ratio come from the spec''s formulas in'
    '% feet: L_w = h, L_u = L_v = h/(0.177 + 0.000823 h)^1.2,'
    '% sigma_w = 0.1 W20, sigma_u = sigma_v = sigma_w/(0.177 + 0.000823 h)^0.4.'
    'ft = 0.3048;'
    'h_m = min(max(-kin.pos_n(3), envp.turb.h_min_m), envp.turb.h_max_m);'
    'h_ft = h_m/ft;'
    'k = 0.177 + 0.000823*h_ft;'
    'L_w = h_m;'
    'L_uv = h_ft/k^1.2 * ft;'
    'sigma_w = 0.1*envp.turb.w20;'
    'sigma_uv = sigma_w/k^0.4;'
    'V = max(norm(kin.vel_n - envp.wind.mean_n), envp.turb.v_min);'
    ''
    'xdot = zeros(5, 1);'
    'T_u = L_uv/V;'
    'xdot(1) = (noise(1) - x(1))/T_u;'
    'turb_u = sigma_uv*sqrt(2*T_u)*x(1);'
    ''
    '[xdot(2:3), turb_v] = second_order(x(2:3), noise(2), L_uv/V, sigma_uv);'
    '[xdot(4:5), turb_w] = second_order(x(4:5), noise(3), L_w/V, sigma_w);'
    'turb_b = [turb_u; turb_v; turb_w];'
    ''
    'function [xdot, y] = second_order(x, n, T, sigma)'
    '% sigma*sqrt(T)*(1 + sqrt(3) T s)/(1 + T s)^2, controllable canonical form.'
    'xdot = [x(2); (n - x(1) - 2*T*x(2))/T^2];'
    'y = sigma*sqrt(T)*(x(1) + sqrt(3)*T*x(2));'
    }, struct('kin', 'Bus: KinematicState'));

add_block('simulink/Continuous/Integrator', [mdl '/int_turb'], ...
    'Position', [620 172 660 208], 'InitialCondition', 'zeros(5, 1)');

%% Algebra: outputs
addFcn(mdl, 'pack_env', [620 40 800 140], {
    'function env = pack_env(rho, pressure_pa, temp_k, turb_b, kin, envp)'
    '% EnvState (ICD-006). Turbulence is rotated from body to NED and added to'
    '% the mean wind only when enabled, so with it off wind_n is the mean exactly.'
    'env.g_n = [0; 0; envp.g];'
    'env.wind_n = envp.wind.mean_n;'
    'if envp.turb.enable'
    '    env.wind_n = env.wind_n + quat_to_dcm(kin.q_nb)*turb_b;'
    'end'
    'env.rho = rho;'
    'env.pressure_pa = pressure_pa;'
    'env.temp_k = temp_k;'
    'env.mag_n = envp.mag_n;'
    }, struct('kin', 'Bus: KinematicState', 'env', 'Bus: EnvState'));

%% Root outports
add_block('simulink/Sinks/Out1', [mdl '/env'], ...
    'Position', [880 83 910 97], 'OutDataTypeStr', 'Bus: EnvState');
add_block('simulink/Sinks/Out1', [mdl '/turb_b'], ...
    'Position', [880 233 910 247]);

%% Wiring
wire(mdl, 'kin_state/1', {'atmosphere/1', 'dryden_turbulence/3', ...
    'pack_env/5'}, 'kin_state');
wire(mdl, 'atmosphere/1', {'pack_env/1'}, 'rho');
wire(mdl, 'atmosphere/2', {'pack_env/2'}, 'pressure_pa');
wire(mdl, 'atmosphere/3', {'pack_env/3'}, 'temp_k');
wire(mdl, 'white_noise/1', {'dryden_turbulence/2'}, 'noise');
wire(mdl, 'int_turb/1', {'dryden_turbulence/1'}, 'x_turb');
wire(mdl, 'dryden_turbulence/1', {'int_turb/1'}, 'xdot_turb');
wire(mdl, 'dryden_turbulence/2', {'pack_env/4', 'turb_b/1'}, 'turb_b');
wire(mdl, 'pack_env/1', {'env/1'}, 'env');

%% Notes on the canvas
note = Simulink.Annotation(mdl, strjoin({
    'plant_environment: gravity, ISA atmosphere, magnetic field, wind (generated by build_plant_environment.m; edit the script, not the diagram)'
    'Input: plant_6dof kin_state (integrator outputs, no feedthrough). Altitude MSL = envp.home.alt_msl_m - pos_n(3).'
    'Turbulence: Dryden MIL-F-8785C low altitude in body axes, rotated to NED with q_nb; off by default.'
    'Parameters: base-workspace struct envp (environment_params.m). Buses: models/common/define_buses.m. Solver: ode4, 0.25 ms.'
    }, newline));
note.Position = [30 360 900 450];
note.HorizontalAlignment = 'left';

%% Check and save
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, mdlFile);
fprintf('Saved %s\n', mdlFile);

%% Local functions
function addFcn(mdl, name, pos, codeLines, dataTypes)
% Add a MATLAB Function block, set its code, make `envp` a parameter (not a
% port), and set the bus types listed in dataTypes (name -> type string).
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = strjoin(codeLines, newline);
envp = chart.find('-isa', 'Stateflow.Data', 'Name', 'envp');
if ~isempty(envp)
    envp.Scope = 'Parameter';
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
