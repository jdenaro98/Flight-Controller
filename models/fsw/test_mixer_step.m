function [cmd, alloc] = test_mixer_step(demand, inj, armed, mix)
%TEST_MIXER_STEP TEST-ONLY mixer for the rate controller tests. NOT FSW.
%   Stands in for fsw_allocation (model 9) until it exists. Do not reuse it
%   as allocation: no airmode, no axis priorities, no thrust_expo.
%
%   demand  ICD-003 TorqueThrustDemand from fsw_rate_ctrl
%   inj     3x1 normalized torque added after the controller (loop
%           measurement injection, test 10); zeros otherwise
%   armed   passed to ActuatorCommand
%   mix     from mixParams in test_fsw_rate_ctrl.m:
%           M (8x4) per-motor thrust_norm from [thrust; torque_b(3)],
%           the pseudo-inverse of the normalized effectiveness built with
%           motor_wrench (same geometry as the plant); active (8x1)
%           marks the motors in use; tn_min =
%           idle^2 (thrust_norm at zero command); idle; report_sat
%           (false hides saturation from the controller: anti-windup off)
%   Normalized torque (ICD-003): 1 on an axis is the moment from moving
%   every motor's thrust_norm by 0.5 in the direction that helps that axis.
%   Per-motor thrust_norm is clamped to [tn_min, 1]; any clip sets every
%   saturated flag (conservative: anti-windup then freezes any integrator
%   pushing further). The plant's thrust curve (plant_thrust_curve = 1:
%   thrust ~ u_esc^2, u_esc = idle + (1 - idle)*u) is inverted so the loop
%   gain does not change with throttle.
%#codegen
v = [double(demand.thrust); double(demand.torque_b) + inj(:)];
act = mix.active(:);
tn = mix.M*v;
clipped = act & (tn < mix.tn_min | tn > 1);
tn = min(max(tn, mix.tn_min), 1);
u = (sqrt(tn) - mix.idle)/(1 - mix.idle);
u = min(max(u, 0), 1).*act;

cmd.t_us = demand.t_us;
cmd.motor = single(u);
cmd.num_motors = uint8(sum(act));
cmd.armed = armed;

alloc.t_us = demand.t_us;
alloc.saturated = repmat(any(clipped) && mix.report_sat, 4, 1);
end
