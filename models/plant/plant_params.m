function veh = plant_params(airframe)
%PLANT_PARAMS Default parameters for plant_6dof.
%   veh = plant_params() returns the struct the model reads as the base
%   workspace variable `veh`. Tests copy it, change fields, and pass it back
%   with Simulink.SimulationInput/setVariable.
%   veh = plant_params('7in') returns the 7" quad (the project's vehicle;
%   placeholder mass and inertia until the frame is weighed). The default
%   is still the 5" set that models 1 to 5 were verified with.
if nargin < 1
    airframe = '5in';
end

switch lower(airframe)
    case '5in'
        veh.mass = 0.65;                  % kg
        veh.inertia = diag([3e-3 3e-3 5e-3]);   % kg*m^2, body FRD, about the CG
    case '7in'
        veh.mass = 1.0;                   % kg, 7" frame + 6S pack (placeholder)
        veh.inertia = diag([7e-3 7e-3 13e-3]);  % kg*m^2 (placeholder)
    otherwise
        error('plant_params:airframe', 'Unknown airframe ''%s''.', airframe);
end

% Quadratic drag per body axis, scaled by air density:
%   F_drag_b = -(rho/rho_ref) * drag_coeff .* v_rel_b .* |v_rel_b|
% drag_coeff is the sea-level value (at rho_ref).
veh.drag_coeff = [0.1; 0.1; 0.2];         % N/(m/s)^2 at rho_ref
veh.rho_ref = 1.225;                      % kg/m^3, ISA sea level

% Ground plane z_n = 0 as a spring-damper: 30 Hz, critically damped for the
% vehicle mass. Horizontal and angular damping only act while in contact so
% the vehicle stops sliding and spinning once it is down.
wn = 2*pi*30;                             % rad/s
veh.contact.k = veh.mass*wn^2;            % N/m
veh.contact.c = 2*veh.mass*wn;            % N/(m/s)
veh.contact.c_horiz = 2*veh.mass*wn;      % N/(m/s), viscous stand-in for friction
veh.contact.c_ang = 2*diag(veh.inertia)*wn;  % N*m/(rad/s), per body axis

% Gain of the term that pulls |q| back to 1: lambda*(1 - q'*q)*q
veh.quat_norm_gain = 5;                   % 1/s

% Initial conditions
veh.pos0_n = [0; 0; 0];                   % m, NED
veh.vel0_n = [0; 0; 0];                   % m/s, NED
veh.q0_nb = [1; 0; 0; 0];                 % body->NED, scalar first
veh.omega0_b = [0; 0; 0];                 % rad/s, body
end
