function x = est_attitude_update(x, gyro_b, accel_b, est)
%EST_ATTITUDE_UPDATE One 1 kHz Mahony step: gyro propagation, tilt
%   correction, heading-only mag correction (gated on norm and dip), gyro
%   bias integral with anti-windup.
%   Tilt reference: the GPS acceleration reference from est_gps_accel_ref.m
%   while it is fresh and GPS shows a real horizontal acceleration (handles
%   sustained accelerations); otherwise gravity, with the accel
%   down-weighted when |f| is away from g. Gravity is the better reference
%   when not accelerating (no GPS velocity noise), and right after an IMU
%   clip (the GPS reference window holds the corrupted samples).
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
    e_acc = w_acc*cross(-accel_b/nf, R(3, :).');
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
