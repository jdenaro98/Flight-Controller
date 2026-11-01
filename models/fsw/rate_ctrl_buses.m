function rate_ctrl_buses(rate)
%RATE_CTRL_BUSES Create the RateCtrlState and RateCtrlStatus buses.
%   The controller's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns RateCtrlState (and rate_x0, its initial value) and
%   RateCtrlStatus in the base workspace. The ICD-003 messages themselves
%   are in common/define_buses.m.
if nargin < 1
    rate = rate_ctrl_params();
end
x0 = rate_ctrl_state_init(rate);
assignBus('RateCtrlState', x0, 'fsw_rate_ctrl state (rate_ctrl_state_init.m)');
assignin('base', 'rate_x0', x0);

% Status: same fields as rate_ctrl_step.m fills in.
z3 = zeros(3, 1, 'like', rate.dt);
st = struct('t_us', uint64(0), 'p', z3, 'i', z3, 'd', z3, 'ff', z3, ...
    'frozen', false(3, 1), 'clamped', false(3, 1), 'active', false, ...
    'nonfinite_count', uint32(0));
assignBus('RateCtrlStatus', st, ['fsw_rate_ctrl terms and anti-windup flags ' ...
    '(ICD-003 open item ControllerStatus), for logging and autotune']);
end

function assignBus(name, value, description)
info = Simulink.Bus.createObject(value);
b = evalin('base', info.busName);
b.Description = description;
assignin('base', name, b);
evalin('base', ['clear ' info.busName]);
end
