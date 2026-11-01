function mode_logic_buses(ml)
%MODE_LOGIC_BUSES Create the ModeLogicState and ModeLogicStatus buses.
%   The mode logic's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns ModeLogicState (and ml_x0, its initial value) and
%   ModeLogicStatus in the base workspace. The ICD-001/002/003 messages
%   themselves are in common/define_buses.m.
if nargin < 1
    ml = mode_logic_params();
end
x0 = mode_logic_state_init(ml);
assignBus('ModeLogicState', x0, 'fsw_mode_logic state (mode_logic_state_init.m)');
assignin('base', 'ml_x0', x0);

% Status: same fields as mode_logic_step.m fills in.
z = zeros('like', ml.dt);
st = struct('t_us', uint64(0), 'mode_requested', uint8(0), 'rc_ok', false, ...
    'rc_lost', false, 'arm_checks', uint16(0), 'landed', false, 'batt_v_cell', z, ...
    'batt_low', false, 'batt_crit', false, 'hover_thrust', z, 'xy_hold', false, ...
    'z_hold', false, 'rtl_phase', uint8(0), 'sticks', zeros(4, 1, 'like', ml.dt), ...
    'nonfinite_count', uint32(0));
assignBus('ModeLogicStatus', st, ['fsw_mode_logic requested mode, RC and battery ' ...
    'state, arming checks, land detector, holds and hover-thrust estimate, for ' ...
    'telemetry and logging']);
end

function assignBus(name, value, description)
info = Simulink.Bus.createObject(value);
b = evalin('base', info.busName);
b.Description = description;
assignin('base', name, b);
evalin('base', ['clear ' info.busName]);
end
