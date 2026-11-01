function cfg = closed_loop_setup(varargin)
%CLOSED_LOOP_SETUP Buses and one parameter set in the base workspace.
%   closed_loop_setup() defines every bus harness_closed_loop needs and
%   assigns closed_loop_params('quad_x_7in') to base workspace variables, so
%   the model updates and runs from the diagram.
%   cfg = closed_loop_setup(vehicle, name, value, ...) does the same for
%   those closed_loop_params arguments and returns the set.
modelsDir = fileparts(fileparts(mfilename('fullpath')));
addpath(modelsDir, fullfile(modelsDir, 'fsw'));
setup_model_paths();
if nargin == 0
    varargin = {'quad_x_7in'};
end
cfg = closed_loop_params(varargin{:});
define_buses();
estimator_buses(cfg.est);
rate_ctrl_buses(cfg.rate);
att_ctrl_buses(cfg.att);
pos_ctrl_buses(cfg.pos);
mode_logic_buses(cfg.ml);
alloc_buses(cfg.alloc);
autotune_buses(cfg.at);
for f = fieldnames(cfg).'
    assignin('base', f{1}, cfg.(f{1}));
end
end
