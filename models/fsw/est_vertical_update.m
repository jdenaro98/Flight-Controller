function x = est_vertical_update(x, a_up, new_baro, est)
%EST_VERTICAL_UPDATE Baro + accel altitude, 3rd-order complementary filter.
%   States: h (m above the start point, up), vh (m/s up), ab (vertical accel
%   bias). Predict every 1 ms with the gravity-free vertical acceleration;
%   correct at each new baro sample with gains 3w, 3w^2, w^3 (triple pole at
%   est.alt_omega). The start point is taken as altitude 0: the estimator
%   assumes it boots on the ground at home (HomePosition).
%#codegen
dt = est.dt;
if ~x.alt_ok
    if x.baro_age < est.baro_timeout_s
        x.baro_off = x.baro_alt;
        x.h = zeros('like', dt);
        x.vh = zeros('like', dt);
        x.ab = zeros('like', dt);
        x.alt_ok = true;
    end
    return
end
x.h = x.h + x.vh*dt;
x.vh = x.vh + (a_up - x.ab)*dt;
if new_baro && x.baro_dt > 0
    w = est.alt_omega;
    db = x.baro_dt;
    e = (x.baro_alt - x.baro_off) - x.h;
    x.h = x.h + 3*w*e*db;
    x.vh = x.vh + 3*w^2*e*db;
    x.ab = x.ab - w^3*e*db;
end
end
