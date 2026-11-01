function pp = propulsion_params(preset)
%PROPULSION_PARAMS Default parameters for plant_propulsion.
%   pp = propulsion_params() returns the 5" quad-X set; pp =
%   propulsion_params('hex_x') returns a hex-X with the same motors and arm
%   radius. pp = propulsion_params('quad_x_7in') returns the 7" quad-X (the
%   project's vehicle; placeholder motor and prop numbers until there is
%   thrust-stand data); pp = propulsion_params('hex_x_7in') the same arms,
%   motors and props on a hex-X frame. The 5" set stays the default because models 1 to 5
%   were verified with it. The model reads it as the base workspace variable `pp`. Tests
%   copy it, change fields, and pass it back with
%   Simulink.SimulationInput/setVariable.
%
%   Group and field names follow ICD-005 (frame.*, prop.*, batt.*). Arrays
%   always have 8 slots (ICD-004); slots past frame.num_motors are zero.
%   Motor index order follows PX4:
%     quad-X: 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW
%     hex-X:  1 right CW, 2 left CCW, 3 front-left CW, 4 rear-right CCW,
%             5 front-right CCW, 6 rear-left CW
if nargin < 1
    preset = 'quad_x';
end

arm = 0.08;                               % m, x and y offset of each quad-X motor
is7 = any(strcmpi(preset, {'quad_x_7in', 'hex_x_7in'}));
if is7
    arm = 0.11;                           % m, ~310 mm motor-to-motor diagonal
end
switch lower(preset)
    case {'quad_x', 'quad_x_7in'}
        pos_xy = arm*[ 1 -1  1 -1
                       1 -1 -1  1];
        dir = [1 1 -1 -1];
    case {'hex_x', 'hex_x_7in'}
        % Same arm radius as the quad. Angles from body +x towards +y.
        ang = deg2rad([90 -90 -30 150 30 -150]);
        pos_xy = sqrt(2)*arm*[cos(ang); sin(ang)];
        dir = [-1 1 -1 1 1 -1];
    otherwise
        error('propulsion_params:preset', 'Unknown preset ''%s''.', preset);
end
n = numel(dir);

% FRAME (ICD-005)
pp.frame.num_motors = n;
pp.frame.motor_pos_b = zeros(3, 8);       % m, relative to the CG, body FRD
pp.frame.motor_pos_b(1:2, 1:n) = pos_xy;
pp.frame.motor_dir = zeros(8, 1);         % +1 CCW, -1 CW viewed from above
pp.frame.motor_dir(1:n) = dir;
pp.frame.motor_axis_b = zeros(3, 8);      % unit thrust direction, body FRD
pp.frame.motor_axis_b(3, 1:n) = -1;

% PROPULSION (ICD-005)
pp.prop.kt = 1.2e-6;                      % N/(rad/s)^2
pp.prop.kq = 2e-8;                        % N*m/(rad/s)^2
pp.prop.omega_max = 3100;                 % rad/s at full command
pp.prop.tau_motor = 0.03;                 % s, first-order motor lag
pp.prop.idle = 0.05;                      % minimum armed output
% The plant's own thrust curve (truth), separate from the FSW's
% prop.thrust_expo: thrust_norm = (1-e)*u_esc + e*u_esc^2 and
% omega_ss = omega_max*sqrt(thrust_norm). e = 1 gives omega_ss = omega_max*u_esc.
pp.prop.plant_thrust_curve = 1;
if is7
    % 7" prop on a 2806.5 1300 KV class motor, 6S (placeholders): 15.9 N
    % per motor at full command, thrust-to-weight ~6.5 at 1.0 kg.
    pp.prop.kt = 3.0e-6;                  % N/(rad/s)^2
    pp.prop.kq = 5.4e-8;                  % N*m/(rad/s)^2 (kq/kt = 0.018 m)
    pp.prop.omega_max = 2300;             % rad/s (~22,000 rpm loaded)
    pp.prop.tau_motor = 0.045;            % s, heavier prop than the 5"
end

% BATTERY (ICD-005). No sag yet: batt_v = cells*v_cell_nominal.
pp.batt.cells = 4;
if is7
    pp.batt.cells = 6;
end
pp.batt.v_cell_nominal = 4.0;             % V/cell

% Sim-only options and initial conditions
% Thrust and torque scale with air density: T = (rho/rho_ref)*kt*omega^2.
% kt and kq are the sea-level values (at rho_ref). Turn off only to isolate
% propulsion from the environment in a test.
pp.sim.rho_scaling = true;
pp.sim.rho_ref = 1.225;                   % kg/m^3, ISA sea level
pp.sim.omega0 = zeros(8, 1);              % rad/s, initial motor speeds
end
