function [B, M, tn_min, ok] = alloc_init(alloc)
%ALLOC_INIT Effectiveness matrix and mixer from the frame geometry.
%   [B, M, tn_min, ok] = alloc_init(alloc) uses the geometry fields of
%   alloc (alloc_params.m: num_motors, motor_pos_b, motor_axis_b,
%   motor_dir, kq_over_kt, idle, thrust_expo). Runs at boot and on a
%   parameter change, not in the 1 kHz step. Outputs take the class of
%   alloc.idle.
%   B       4x8 normalized effectiveness (ICD-003): normalized
%           [thrust; torque_b] per unit of each motor's thrust_norm.
%           Thrust row: the motor's share of the total thrust along body
%           -z at full thrust (1/n for n identical upright motors). Torque
%           rows: the motor's moment per newton (motor_wrench, the same
%           helper the plant uses) over tau_max/T_max = 0.5*sum|moment|,
%           so torque 1 is every motor's thrust moving by half its full
%           thrust in the direction that helps that axis.
%   M       8x4 mixer, the pseudo-inverse B'*(B*B')^-1 (exact inverse in
%           the linear range; for a quad-X every entry is 1 or +/-0.5).
%           Unused slots are zero. Column 1 is the pure-collective
%           direction allocation shifts along when it desaturates.
%   tn_min  thrust_norm at command 0 (idle, on the thrust curve)
%   ok      false if B is rank deficient (a degenerate layout, e.g. no
%           yaw authority) or a motor would lose thrust when the
%           collective rises; the caller must not fly then
%#codegen
like = alloc.idle;
n = double(alloc.num_motors);
B = zeros(4, 8, 'like', like);
M = zeros(8, 4, 'like', like);
e = alloc.thrust_expo;
tn_min = (1 - e)*alloc.idle + e*alloc.idle^2;

fz = zeros(1, n, 'like', like);
mo = zeros(3, n, 'like', like);
for i = 1:n
    u = zeros(8, 1, 'like', like);
    u(i) = 1;
    [f, m] = motor_wrench(u, alloc.kq_over_kt*u, alloc.motor_pos_b, ...
        alloc.motor_axis_b, alloc.motor_dir, n);
    fz(i) = -f(3);                                % thrust along body -z, per N
    mo(:, i) = m;                                 % N*m per N
end
tauPerT = 0.5*sum(abs(mo), 2);
ok = n >= 4 && sum(fz) > 0 && all(tauPerT > 0);
if ~ok
    return
end
Bn = [fz/sum(fz); mo./tauPerT];
G = Bn*Bn.';
ok = rcond(G) > 1e-6;
if ~ok
    return
end
B(:, 1:n) = Bn;
M(1:n, :) = Bn.'/G;
ok = all(M(1:n, 1) > 0);
end
