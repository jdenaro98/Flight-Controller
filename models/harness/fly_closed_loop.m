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
if cfg.fsw_host == 1
    for k = 1:size(names, 1)
        r.(names{k, 1}) = busToStruct(so.logsout.get(names{k, 2}).Values);
    end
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
