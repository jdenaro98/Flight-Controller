function q = est_attitude_init(accel_b, mag_b, est)
%EST_ATTITUDE_INIT Attitude from one accel and one mag sample (vehicle at rest).
%   Roll and pitch from the gravity direction, yaw from the mag field
%   leveled with that roll/pitch, compared with the expected declination.
%#codegen
f = accel_b;
roll = atan2(-f(2), -f(3));
pitch = atan2(f(1), sqrt(f(2)^2 + f(3)^2));
% Mag in the level frame (yaw = 0), then heading of its horizontal part.
R_level = quat_to_dcm(euler_to_quat(roll, pitch, zeros('like', roll)));
m = R_level*mag_b;
ref = est.mag_ref_n;
yaw = atan2(ref(2), ref(1)) - atan2(m(2), m(1));
q = euler_to_quat(roll, pitch, yaw);
end
