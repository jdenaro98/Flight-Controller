function alloc_buses(alloc)
%ALLOC_BUSES Create the AllocState and AllocLog buses.
%   The allocation's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns AllocState (and alloc_x0, its initial value) and
%   AllocLog in the base workspace. The ICD-003/004 messages themselves
%   (TorqueThrustDemand, AllocationStatus, ActuatorCommand) are in
%   common/define_buses.m.
if nargin < 1
    alloc = alloc_params();
end
x0 = alloc_state_init(alloc);
assignBus('AllocState', x0, 'fsw_allocation state (alloc_state_init.m)');
assignin('base', 'alloc_x0', x0);

% Log: same fields as alloc_step.m fills in.
one = ones('like', alloc.dt);
st = struct('t_us', uint64(0), 'thrust_norm', zeros(8, 1, 'like', alloc.dt), ...
    'achieved', zeros(4, 1, 'like', alloc.dt), 'rp_scale', one, 'yaw_scale', one, ...
    'thrust_shift', zeros('like', alloc.dt), 'airmode', false, 'active', false, ...
    'nonfinite_count', uint32(0));
assignBus('AllocLog', st, ['fsw_allocation per-motor thrust, delivered demand and ' ...
    'desaturation terms, for logging and tuning']);
end

function assignBus(name, value, description)
info = Simulink.Bus.createObject(value);
b = evalin('base', info.busName);
b.Description = description;
assignin('base', name, b);
evalin('base', ['clear ' info.busName]);
end
