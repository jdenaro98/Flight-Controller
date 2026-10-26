function [force_b, moment_b] = motor_wrench(thrust, torque, pos_b, axis_b, dir, num_motors)
%MOTOR_WRENCH Body force and moment at the CG from per-motor thrust and drag torque.
%   thrust, torque: per-motor thrust (N) and prop drag torque (N*m), vectors
%   of length >= num_motors. pos_b, axis_b: 3xN motor positions relative to
%   the CG and unit thrust directions, body FRD. dir: +1 CCW / -1 CW viewed
%   from above (ICD-000). Only the first num_motors slots are summed.
%
%     F = sum T_i a_i
%     M = sum( r_i x (T_i a_i) - dir_i Q_i a_i )
%
%   With a_i = [0 0 -1] the reaction term is +dir_i Q_i on body z, so a CCW
%   prop yaws the body positive (ICD-000). Shared by plant_propulsion and
%   allocation (which can build its effectiveness matrix by calling this with
%   unit thrust or torque on one motor at a time).
%#codegen
force_b = zeros(3, 1, 'like', thrust);
moment_b = zeros(3, 1, 'like', thrust);
n = min(double(num_motors), numel(thrust));
for i = 1:n
    a_i = cast(axis_b(:, i), 'like', thrust);
    f_i = thrust(i)*a_i;
    force_b = force_b + f_i;
    moment_b = moment_b + cross(cast(pos_b(:, i), 'like', thrust), f_i) ...
        - cast(dir(i), 'like', thrust)*torque(i)*a_i;
end
end
