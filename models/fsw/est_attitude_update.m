function x = est_attitude_update(x, gyro_b, accel_b, est)
%EST_ATTITUDE_UPDATE One 1 kHz Mahony step: gyro propagation, tilt
%   correction, heading-only mag correction (gated on norm and dip), gyro
%   bias integral with anti-windup.
%   Tilt reference: the GPS acceleration reference from est_gps_accel_ref.m
%   while it is fresh and GPS shows a real horizontal acceleration (handles
%   sustained accelerations); otherwise gravity, with the accel
%   down-weighted when |f| is away from g and when the tilt error it
%   implies is large (see below). Gravity is the better reference
%   when not accelerating (no GPS velocity noise), and right after an IMU
%   clip (the GPS reference window holds the corrupted samples).
%   Tilt-error gate: a multirotor's accelerometer measures thrust (plus
%   drag), not gravity, so while it holds a bank and accelerates sideways
%   the gravity reference says "level" and the correction drags the
%   estimate off by the bank angle at kp_acc. |f| barely changes (1.5% at
%   10 deg), so the norm gate misses it. A real estimator error grows slowly
%   (gyro bias) and is kept small by this same correction, so a gravity
%   error above acc_err_lo is taken as horizontal acceleration: the weight
%   falls linearly to 0 at acc_err_hi. If the error stays large for
%   acc_err_hold_s, it is taken as real and corrected at full weight again
%   (no permanent lockout without GPS). The post-clip boost bypasses it.
%   Error convention (Mahony): e = v_measured x v_predicted, both in body;
%   omega_used = gyro - bias + kp*e, bias_dot = -ki*e.
%#codegen
dt = est.dt;
g = est.g;
R = quat_to_dcm(x.q);                 % R_NB

e_acc = zeros(3, 1, 'like', g);
w_acc = zeros('like', g);
nf = norm(accel_b);
if est.acc_gps_comp && x.e_gps_age < est.acc_ref_max_age_s ...
        && x.a_gps_h > est.acc_ref_min_mps2 && x.boost <= 0
    % GPS reference (computed in N at the last fix).
    w_acc = ones('like', g);
    e_acc = R.'*x.e_gps_n;
elseif nf > 0.1*g
    % Gravity reference: measured "down" (-f/|f|) against predicted down
    % (R_NB' * [0 0 1]).
    w_acc = ones('like', g);
    if est.acc_gating
        w_acc = max(zeros('like', g), 1 - abs(nf - g)/(est.acc_gate*g));
    end
    e_g = cross(-accel_b/nf, R(3, :).');
    if est.acc_err_gating && x.boost <= 0
        s_lo = sin(est.acc_err_lo);
        s_hi = sin(est.acc_err_hi);
        w_err = min(max((s_hi - norm(e_g))/(s_hi - s_lo), zeros('like', g)), ones('like', g));
        if w_err < 1
            x.acc_err_t = x.acc_err_t + dt;
        else
            x.acc_err_t = zeros('like', g);
        end
        if x.acc_err_t > est.acc_err_hold_s
            w_err = ones('like', g);
        end
        w_acc = w_acc*w_err;
    end
    e_acc = w_acc*e_g;
end

% Mag: heading only. Project measured and reference fields onto the
% horizontal plane in N; their cross product is vertical, so it cannot tilt.
e_mag = zeros(3, 1, 'like', g);
x.mag_ok = false;
if x.mag_age < est.mag_timeout_s
    m_n = R*x.mag_b;
    ref = est.mag_ref_n;
    nm = norm(m_n);
    nr = norm(ref);
    if nm > 0 && abs(nm - nr) <= est.mag_norm_gate*nr ...
            && abs(asin(m_n(3)/nm) - asin(ref(3)/nr)) <= est.mag_dip_gate
        mh = [m_n(1); m_n(2); 0];
        rh = [ref(1); ref(2); 0];
        e_mag = R.'*cross(mh/norm(mh), rh/norm(rh));
        x.mag_ok = true;
    end
end

kp = est.kp_acc;
if x.boost > 0
    kp = est.boost_kp;
    x.boost = max(zeros('like', g), x.boost - dt);
end
w = gyro_b - x.bias + kp*e_acc + est.kp_mag*e_mag;
% Anti-windup: a large error (startup, after a clip) is attitude error, not
% bias; integrating it would leave a bias error behind.
e = e_acc + e_mag;
if norm(e) < est.ki_err_max
    x.bias = min(max(x.bias - est.ki*e*dt, -est.bias_max), est.bias_max);
end
x.q = x.q + 0.5*quat_mul(x.q, [0; w])*dt;
x.q = x.q/norm(x.q);

% Tilt uncertainty: shrinks toward att_std_min while accel aiding is on,
% grows at att_std_growth while it is off (w_acc = 0).
x.att_std = x.att_std + est.att_std_growth*dt*(1 - w_acc) ...
    - (x.att_std - est.att_std_min)*w_acc*dt/est.att_std_tau;
end
