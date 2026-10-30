function s = pos_ctrl_state_init(pos)
%POS_CTRL_STATE_INIT Initial position controller state (all of it, in one struct).
%   s = pos_ctrl_state_init(pos). Numeric fields take the class of pos.dt
%   (single in the model, double in the numerics test). The model holds s
%   in one Unit Delay (bus PosCtrlState, made by pos_ctrl_buses.m).
z = zeros(3, 1, 'like', pos.dt);

s.initialized = false;                % integrators and filters seeded on the next enabled step
s.integ = z;                          % m/s^2, velocity integrator (N frame)
s.acc_f = z;                          % m/s^2, filtered VehicleState.accel_n (D-term)
s.yaw_hold = zeros('like', pos.dt);   % rad, held/integrated heading while yaw_rad is NaN
s.yaw_holding = false;                % yaw_hold latched
s.nonfinite_count = uint32(0);        % steps skipped on non-finite inputs
end
