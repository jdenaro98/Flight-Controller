function estimator_buses(est)
%ESTIMATOR_BUSES Create the EstimatorState bus from estimator_state_init.
%   The estimator's whole state is one bus so the model can hold it in one
%   Unit Delay. Assigns EstimatorState (and est_x0, the initial value) in the
%   base workspace.
if nargin < 1
    est = estimator_params();
end
x0 = estimator_state_init(est);
info = Simulink.Bus.createObject(x0);
b = evalin('base', info.busName);
b.Description = 'fsw_estimator state (estimator_state_init.m)';
assignin('base', 'EstimatorState', b);
evalin('base', ['clear ' info.busName]);
assignin('base', 'est_x0', x0);
end
