function [gps, e] = gps_step(t, pos_d, vel_d, n_pos, n_white, n_vel, e, sp, home)
%GPS_STEP One GNSS fix (u-blox M10, NAV-PVT style), ICD-001 GpsFix.
%   pos_d, vel_d: truth NED position and velocity already delayed by
%   sp.gps.latency_s, so the fix describes t - latency and t_us says so.
%   Position error is a per-axis Gauss-Markov process (state e, carried by a
%   Unit Delay) plus white noise; the position is converted to LLA about home
%   exactly (through ECEF). Accuracy fields are filled from the error model's
%   sigmas, as a receiver would report its own estimate.
%#codegen
phi = exp(-1/(sp.gps.rate_hz*sp.gps.pos_tau_s));
pos = pos_d + e + sp.gps.pos_white_m*n_white;
e = phi*e + sp.gps.pos_sigma_m.*sqrt(1 - phi^2).*n_pos;
[lat, lon, alt] = ned_to_lla(pos, home);
vel = vel_d + sp.gps.vel_sigma_mps*n_vel;

valid = t >= sp.gps.latency_s - 1e-9;   % the delay line holds zeros before that
s = sp.gps.pos_sigma_m;
w2 = sp.gps.pos_white_m^2;
gps.t_us = uint64(round(max(t - sp.gps.latency_s, 0)*1e6));
gps.lat_rad = lat;
gps.lon_rad = lon;
gps.alt_m = single(alt);
gps.vel_n = single(vel);
gps.h_acc_m = single(sqrt(s(1)^2 + s(2)^2 + 2*w2));
gps.v_acc_m = single(sqrt(s(3)^2 + w2));
gps.s_acc_mps = single(sp.gps.vel_sigma_mps);
gps.num_sats = uint8(sp.gps.num_sats);
gps.fix_type = uint8(0);
gps.valid = valid;
if valid
    gps.fix_type = uint8(sp.gps.fix_type);
end
end
