function cfg = closed_loop_params(vehicle, varargin)
%CLOSED_LOOP_PARAMS Every variable harness_closed_loop reads, for one vehicle.
%   cfg = closed_loop_params(vehicle) returns the variables as fields of a
%   struct: fly_closed_loop.m passes each one to the model with setVariable,
%   and the model's load callback puts the 'quad_x_7in' set in the base
%   workspace.
%
%   vehicle: 'quad_x_7in' or 'hex_x_7in'. This is the only place the two
%   differ, and only in parameters: pp (ICD-005 frame.*) and what follows
%   from it, alloc, alloc_x0 and the hover collective (pos.hover_thrust,
%   ml.hover_thrust and the estimator's clamps). The gains are the same.
%
%   Name/value options:
%     'use_truth'  false  true feeds the plant's truth VehicleState to mode
%                         logic and the controllers (M2), false fsw_estimator
%                         (M3). Selects the variant at the ICD-002 boundary.
%     'fsw_host'   1      Variant at the FSW boundary: 1 MIL (the Simulink
%                         models), 2 SIL, 3 HIL (see fly_closed_loop.m; quad only).
%     'ideal'      false  true turns the sensor errors off, keeping the IMU
%                         filter delay (ICD-001).
%     'wind_n'     [0;0;0] m/s, mean wind, NED
%     'turbulence' false  true adds Dryden turbulence (envp.turb)
p = inputParser;
p.addRequired('vehicle', @(v) any(strcmp(v, {'quad_x_7in', 'hex_x_7in'})));
p.addParameter('use_truth', false);
p.addParameter('fsw_host', 1);
p.addParameter('ideal', false);
p.addParameter('wind_n', [0; 0; 0]);
p.addParameter('turbulence', false);
p.parse(vehicle, varargin{:});
o = p.Results;

% Simulation side (ICD-005 frame.*, prop.*; ICD-006)
cfg.veh = plant_params('7in');
cfg.veh.pos0_n = [0; 0; 0];               % on the ground at home
cfg.pp = propulsion_params(vehicle);
cfg.envp = environment_params();
cfg.envp.wind.mean_n = o.wind_n(:);
cfg.envp.turb.enable = o.turbulence;
cfg.sp = sensor_params('ideal', o.ideal);
if o.ideal
    cfg.sp.imu.aaf_enable = true;
    cfg.sp = sensor_params_derive(cfg.sp);
end

% Flight software parameters
cfg.est = estimator_params();
cfg.est_x0 = estimator_state_init(cfg.est);
cfg.rate = rate_ctrl_params();
cfg.rate_x0 = rate_ctrl_state_init(cfg.rate);
cfg.att = att_ctrl_params();
cfg.pos = pos_ctrl_params();
cfg.ml = mode_logic_params();
cfg.at = autotune_params(cfg.rate);
cfg.at_x0 = autotune_state_init(cfg.at);
cfg.alloc = alloc_params(cfg.pp);
cfg.alloc_x0 = alloc_state_init(cfg.alloc);

% Hover collective of this frame at the home air density (mass, thrust per
% motor, motor count): what the 0.154 in the parameter files is on the quad.
rho = isa_troposphere(cfg.envp.home.alt_msl_m, cfg.envp.isa, 0, cfg.envp.g);
thrustMax = cfg.pp.prop.kt*rho/cfg.pp.sim.rho_ref*cfg.pp.prop.omega_max^2;
hover = single(cfg.veh.mass*cfg.envp.g/(cfg.pp.frame.num_motors*thrustMax));
cfg.pos.hover_thrust = hover;
cfg.ml.hover_thrust = hover;
cfg.ml.hte_min = 0.5*hover;
cfg.ml.hte_max = 2*hover;
cfg.pos_x0 = pos_ctrl_state_init(cfg.pos);
cfg.ml_x0 = mode_logic_state_init(cfg.ml);

% Harness
cfg.act_delay_steps = 1;                  % x 0.25 ms, ICD-004 output delay
cfg.rc_period = 0.02;                     % s, RC packet rate
cfg.use_truth = double(o.use_truth);
cfg.fsw_host = o.fsw_host;
end
