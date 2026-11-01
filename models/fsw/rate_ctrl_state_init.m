function s = rate_ctrl_state_init(rate)
%RATE_CTRL_STATE_INIT Initial rate controller state (all of it, in one struct).
%   s = rate_ctrl_state_init(rate). Numeric fields take the class of
%   rate.dt (single in the model, double in the numerics test). The model
%   holds s in one Unit Delay (bus RateCtrlState, made by rate_ctrl_buses.m).
z = zeros(3, 1, 'like', rate.dt);

s.initialized = false;                % rate_prev/sp_prev seeded from the inputs
s.integ = z;                          % integrator, normalized torque
s.rate_prev = z;                      % rad/s, last measured rate (D-term)
s.d_f = z;                            % rad/s^2, filtered measured-rate derivative
s.sp_prev = z;                        % rad/s, last setpoint (feed-forward)
s.ff_f = z;                           % rad/s^2, filtered setpoint derivative
s.u_prev = z;                         % last unclamped output (anti-windup direction)
s.nonfinite_count = uint32(0);        % steps skipped on non-finite inputs
end
