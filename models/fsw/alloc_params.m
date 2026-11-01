function alloc = alloc_params(pp)
%ALLOC_PARAMS Parameters for fsw_allocation (ICD-005 frame.*, prop.*).
%   alloc = alloc_params(pp) returns the struct the model reads as the base
%   workspace variable `alloc`, from a propulsion parameter set pp
%   (propulsion_params.m; default the 7" quad-X placeholders,
%   propulsion_params('quad_x_7in')). Everything numeric is single (flight
%   core).
%
%   The geometry fields are the ICD-005 vehicle configuration; B, M and
%   tn_min are derived from them by alloc_init.m, which the flight core
%   runs at boot and on a parameter change (Rust: allocation::init). Change
%   the geometry by building a new pp and calling this again, never by
%   editing B or M.
if nargin < 1
    pp = propulsion_params('quad_x_7in');
end
s = @single;
n = pp.frame.num_motors;

alloc.num_motors = uint8(n);
alloc.active = (1:8).' <= n;                      % motor slots in use
alloc.motor_pos_b = s(pp.frame.motor_pos_b);      % m, 3x8, relative to the CG, body FRD
alloc.motor_axis_b = s(pp.frame.motor_axis_b);    % 3x8 unit thrust directions
alloc.motor_dir = s(pp.frame.motor_dir(:));       % +1 CCW, -1 CW viewed from above
alloc.kq_over_kt = s(pp.prop.kq/pp.prop.kt);      % m, prop drag torque per N of thrust
alloc.idle = s(pp.prop.idle);                     % command 0 = idle (the ESC driver adds it)
% prop.thrust_expo: the allocation's model of the thrust curve,
% thrust_norm = (1-e)*u_esc + e*u_esc^2. 1 matches the placeholders' plant
% (plant_thrust_curve = 1, thrust ~ omega^2 with omega ~ u_esc).
alloc.thrust_expo = s(1);
alloc.dt = s(1e-3);                               % s, base rate 1 kHz

[alloc.B, alloc.M, alloc.tn_min, ok] = alloc_init(alloc);
if ~ok
    error('alloc_params:geometry', ['Frame geometry gives no usable mixer: ' ...
        'the effectiveness matrix is rank deficient or a motor cannot add thrust.']);
end
end
