function att_ctrl_buses(att)
%ATT_CTRL_BUSES Create the AttCtrlStatus bus.
%   Assigns AttCtrlStatus in the base workspace. The controller's only state
%   is the uint32 nonfinite_count, so there is no state bus. The ICD-003
%   messages themselves are in common/define_buses.m.
if nargin < 1
    att = att_ctrl_params();
end
z3 = zeros(3, 1, 'like', att.dt);
st = struct('t_us', uint64(0), 'err_b', z3, 'limited', false(3, 1), ...
    'active', false, 'nonfinite_count', uint32(0));
info = Simulink.Bus.createObject(st);
b = evalin('base', info.busName);
b.Description = ['fsw_attitude_ctrl attitude error (rad, 2*vec(q_e) after ' ...
    'the tilt-priority blend) and rate-limit flags, for logging and tuning'];
assignin('base', 'AttCtrlStatus', b);
evalin('base', ['clear ' info.busName]);
end
