function [x, flags] = est_status_update(x, rate_b, accel_b, new_gps, gps_h_acc, est)
%EST_STATUS_UPDATE Uncertainty heuristics, validity flags and landed detector.
%   Heuristics (stage 1, no covariance):
%     att_std: set in est_attitude_update (shrinks with accel aiding, grows
%       without), plus a step on each IMU clip.
%     pos_std N/E: on each fix, the receiver's h_acc/sqrt(2) per axis; between
%       fixes it grows like dead reckoning with an acceleration error
%       est.pos_std_acc: d(sigma)/dt = pos_std_acc * time since the fix.
%     pos_std D: est.alt_std while baro arrives, growing at alt_std_growth
%       without it.
%   Flags drop on timeouts set well before the estimate is unusable:
%     att_valid: initialized, att_std < att_std_max, no IMU clip in the last
%       clip_hold_s.
%     vel_valid: fix within gps_vel_timeout_s.
%     pos_valid: fix within gps_pos_timeout_s and pos_std N/E < pos_std_max.
%     alt_valid: baro within baro_timeout_s.
%   on_ground (placeholder until mode logic knows throttle): |f| near g,
%   small rates, small climb rate and within og_alt_tol of the start
%   altitude, all for og_time_s.
%#codegen
dt = est.dt;
if new_gps
    x.pos_std(1:2) = gps_h_acc/sqrt(cast(2, 'like', dt));
else
    x.pos_std(1:2) = x.pos_std(1:2) + est.pos_std_acc*x.gps_age*dt;
end
if x.baro_age < est.baro_timeout_s
    x.pos_std(3) = est.alt_std;
else
    x.pos_std(3) = x.pos_std(3) + est.alt_std_growth*dt;
end
x.pos_std = min(x.pos_std, cast(1e4, 'like', dt));

flags.att_valid = x.att_ok && x.att_std < est.att_std_max && x.clip_hold <= 0;
flags.vel_valid = x.hor_ok && x.gps_age < est.gps_vel_timeout_s;
flags.pos_valid = x.hor_ok && x.gps_age < est.gps_pos_timeout_s ...
    && max(x.pos_std(1:2)) < est.pos_std_max;
flags.alt_valid = x.alt_ok && x.baro_age < est.baro_timeout_s;

still = abs(norm(accel_b) - est.g) < est.og_acc_tol ...
    && max(abs(rate_b)) < est.og_rate_tol ...
    && abs(x.vh) < est.og_vz_tol && x.h < est.og_alt_tol;
if still
    x.og_timer = min(x.og_timer + dt, est.og_time_s);
else
    x.og_timer = zeros('like', dt);
end
flags.on_ground = x.og_timer >= est.og_time_s;
end
