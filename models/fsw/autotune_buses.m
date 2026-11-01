function autotune_buses(at)
%AUTOTUNE_BUSES Create the AutotuneState, RateGains and AutotuneStatus buses.
%   The autotune's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns AutotuneState (and at_x0, its initial value),
%   RateGains and AutotuneStatus in the base workspace.
if nargin < 1
    at = autotune_params();
end
x0 = autotune_state_init(at);
assignBus('AutotuneState', x0, 'fsw_autotune state (autotune_state_init.m)');
assignin('base', 'at_x0', x0);

z3 = zeros(3, 1, 'like', at.dt);
g = struct('t_us', uint64(0), 'kp', z3, 'ki', z3, 'kd', z3, 'kff', z3, 'valid', false);
assignBus('RateGains', g, ['fsw_autotune result: rate gains for the parameter ' ...
    'store to commit at disarm (ICD-005 rate.*), meaningful while valid']);

% Status: same fields as autotune_step.m fills in.
st = struct('t_us', uint64(0), 'state', uint8(0), 'axis', uint8(0), 'freq_index', uint8(0), ...
    'injecting', false, 'abort_reason', uint8(0), 'retries', uint8(0), 'spread', zeros('like', at.dt), 'K', z3, 'tau', z3, ...
    'td', z3, 'fit_err', z3, 'fc_pred', z3, 'pm_pred', z3, 'gm_pred', z3, ...
    'nonfinite_count', uint32(0));
assignBus('AutotuneStatus', st, ['fsw_autotune progress, identified plant per axis ' ...
    'and predicted margins, for telemetry and logging']);
end

function assignBus(name, value, description)
info = Simulink.Bus.createObject(value);
b = evalin('base', info.busName);
b.Description = description;
assignin('base', name, b);
evalin('base', ['clear ' info.busName]);
end
