function pos_ctrl_buses(pos)
%POS_CTRL_BUSES Create the PosCtrlState and PosCtrlStatus buses.
%   The controller's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns PosCtrlState (and pos_x0, its initial value) and
%   PosCtrlStatus in the base workspace. The ICD-003 messages themselves
%   are in common/define_buses.m.
if nargin < 1
    pos = pos_ctrl_params();
end
x0 = pos_ctrl_state_init(pos);
assignBus('PosCtrlState', x0, 'fsw_pos_ctrl state (pos_ctrl_state_init.m)');
assignin('base', 'pos_x0', x0);

% Status: same fields as pos_ctrl_step.m fills in.
z3 = zeros(3, 1, 'like', pos.dt);
f3 = false(3, 1);
st = struct('t_us', uint64(0), 'vel_sp', z3, 'acc_sp', z3, 'integ', z3, ...
    'pos_ctrl', f3, 'vel_limited', f3, 'acc_limited', f3, 'frozen', f3, ...
    'degraded', f3, 'tilt_rad', zeros('like', pos.dt), 'active', false, ...
    'nonfinite_count', uint32(0));
assignBus('PosCtrlStatus', st, ['fsw_pos_ctrl velocity and acceleration ' ...
    'setpoints, limit and anti-windup flags, for logging and tuning']);
end

function assignBus(name, value, description)
info = Simulink.Bus.createObject(value);
b = evalin('base', info.busName);
b.Description = description;
assignin('base', name, b);
evalin('base', ['clear ' info.busName]);
end
