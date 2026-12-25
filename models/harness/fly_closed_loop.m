function r = fly_closed_loop(cfg, mission)
%FLY_CLOSED_LOOP Fly harness_closed_loop and return the log.
%   r = fly_closed_loop(cfg, mission) with cfg from closed_loop_params.m and
%   mission from closed_loop_mission.m. Every cfg field goes to the model as
%   a variable, so nothing is left in the base workspace.
%
%   r has one struct of arrays per signal, rows = samples, field t = time:
%   truth (PlantTruth, on the 1 kHz grid r.t), cmd (ActuatorCommand), fm
%   (FlightMode), st (ModeLogicStatus), ml_pos, att_sp, rate_sp, vs (what
%   the controllers saw), est, demand, pos_status, alloc_status, alloc_log,
%   at_gains, at_status,
%   imu, mag, baro, gps, rc, battery (the FSW's ICD-001 inputs at its own
%   rates). Plus r.cfg, r.mission, r.wall_s.
%
%   cfg.fsw_host == 2 flies the Rust flight core (SIL): build it first with
%   `cargo build --release -p sil` in fsw/. r then has truth, cmd, fm and
%   the ICD-001 inputs only (the core's internals aren't logged).
%
%   cfg.fsw_host == 3 flies it on the board (HIL): flash the firmware with
%   `cargo run --release --features hil` in fsw/boards/nucleo-f767zi, keep the
%   ESC unpowered, close fc-link, and build the PC side with
%   `cargo build --release -p hil` in fsw/. It uses the one ST-LINK port found;
%   setenv('FC_HIL_PORT', name) names another, and 'virtual' runs the core in
%   the library instead, to check the model without a board. Same log as SIL;
%   fm is the newest FlightMode the board sent, up to 10 ms late (fm.t_us).
mdl = 'harness_closed_loop';
modelsDir = fileparts(fileparts(mfilename('fullpath')));
if ~bdIsLoaded(mdl)
    load_system(fullfile(modelsDir, 'harness', [mdl '.slx']));
end
cfg.ml.rtl_alt = single(mission.rtl_alt);
ds = Simulink.SimulationData.Dataset;
ds = ds.addElement(timeseries(mission.rc, mission.t), 'rc_in');
ds = ds.addElement(timeseries(mission.batt, mission.t), 'batt_in');
in = Simulink.SimulationInput(mdl);
for f = fieldnames(cfg).'
    in = in.setVariable(f{1}, cfg.(f{1}));
end
in = in.setExternalInput(ds);
if cfg.fsw_host == 2
    [in, cleanup] = rustSetup(in, cfg, modelsDir, 'sil', 'libfc_sil.a'); %#ok<ASGLU> restores FC_SIL_PARAMS
elseif cfg.fsw_host == 3
    lib = 'libfc_hil.so';
    if ismac
        lib = 'libfc_hil.dylib';
    end
    [in, cleanup] = rustSetup(in, cfg, modelsDir, 'hil', lib); %#ok<ASGLU> restores FC_HIL_PARAMS
end
in = in.setModelParameter('StopTime', num2str(mission.T, 17));
wall = tic;
so = sim(in);
r.wall_s = toc(wall);
if ~isempty(so.ErrorMessage)
    error('fly_closed_loop:sim', '%s', so.ErrorMessage);
end
r.truth = busToStruct(so.yout.get('plant_truth').Values);
r.cmd = busToStruct(so.yout.get('actuator_cmd').Values);
r.t = r.cmd.t;
names = {'fm', 'flight_mode'; 'st', 'ml_status'; 'ml_pos', 'ml_pos_sp'; 'att_sp', 'att_sp'
         'rate_sp', 'rate_sp'; 'vs', 'vehicle_state'; 'est', 'est_state'; 'demand', 'demand'
         'pos_status', 'pos_status'; 'alloc_status', 'alloc_status'; 'alloc_log', 'alloc_log'
         'at_gains', 'at_gains'; 'at_status', 'at_status'
         'imu', 'imu_1k'; 'mag', 'mag_1k'; 'baro', 'baro_1k'; 'gps', 'gps_1k'
         'rc', 'rc_500'; 'battery', 'battery_500'};
if cfg.fsw_host >= 2
    names = names(ismember(names(:, 1), {'fm', 'imu', 'mag', 'baro', 'gps', 'rc', 'battery'}), :);
end
for k = 1:size(names, 1)
    r.(names{k, 1}) = busToStruct(so.logsout.get(names{k, 2}).Values);
end
% PlantTruth comes at the plant step: bring the vector fields to the 1 kHz grid.
for f = {'pos_n', 'vel_n', 'q_nb'}
    r.truth.(f{1}) = interp1(r.truth.t, r.truth.(f{1}), r.t, 'previous');
end
r.truth.on_ground = interp1(r.truth.t, double(r.truth.on_ground), r.t, 'previous') > 0.5;
r.truth.t = r.t;
r.cfg = cfg;
r.mission = mission;
end

function [in, cleanup] = rustSetup(in, cfg, modelsDir, host, libName)
% fsw_sil and fsw_hil (host 'sil' or 'hil'): write the flight software's
% parameter sets where the Rust side reads them (FC_SIL_PARAMS: the core flies
% them; FC_HIL_PARAMS: checked against what the firmware has built in) and
% point the model's custom code at the Rust library (cargo build --release -p
% <host>, in fsw/) and the glue in <host>/.
repoDir = fileparts(modelsDir);
lib = fullfile(repoDir, 'fsw', 'target', 'release', libName);
if ~isfile(lib)
    error(['fly_closed_loop:' host], ['%s is missing: build it with\n' ...
        '  cd %s && cargo build --release -p %s'], lib, fullfile(repoDir, 'fsw'), host);
end
glueDir = fullfile(modelsDir, 'harness', host);
glue = ['fc_' host '_sim'];
var = ['FC_' upper(host) '_PARAMS'];
json = [tempname '_fsw_params.json'];
fsw = struct('est', cfg.est, 'rate', cfg.rate, 'att', cfg.att, 'pos', cfg.pos, ...
    'ml', cfg.ml, 'alloc', cfg.alloc);
fid = fopen(json, 'w');
fprintf(fid, '%s', jsonencode(fsw));
fclose(fid);
old = getenv(var);
setenv(var, json);
cleanup = onCleanup(@() restore(var, old, json));
in = in.setModelParameter( ...
    'SimCustomHeaderCode', ['#include "' glue '.h"'], ...
    'SimUserIncludeDirs', strjoin({glueDir, fullfile(repoDir, 'fsw', host, 'include')}, newline), ...
    'SimUserSources', fullfile(glueDir, [glue '.c']), ...
    'SimUserLibraries', lib, ...
    'SimCustomInitializer', [glue '_start();'], ...
    'SimCustomTerminator', [glue '_term();']);
end

function restore(var, old, json)
setenv(var, old);
if isfile(json)
    delete(json);
end
end

function o = busToStruct(v)
% Bus logged as a struct of timeseries -> struct of arrays, keeping integer
% and logical types.
names = fieldnames(v);
o = struct('t', v.(names{1}).Time);
for k = 1:numel(names)
    d = v.(names{k}).Data;
    if size(d, 1) ~= numel(o.t)
        d = reshape(d, [], numel(o.t)).';
    end
    if isa(d, 'single')
        d = double(d);
    end
    o.(names{k}) = d;
end
end
