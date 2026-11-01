function q = euler_to_quat(roll, pitch, yaw)
%EULER_TO_QUAT q_nb from ZYX Euler angles (rad), Hamilton, scalar first.
%#codegen
cr = cos(roll/2); sr = sin(roll/2);
cp = cos(pitch/2); sp = sin(pitch/2);
cy = cos(yaw/2); sy = sin(yaw/2);
q = [cr*cp*cy + sr*sp*sy
     sr*cp*cy - cr*sp*sy
     cr*sp*cy + sr*cp*sy
     cr*cp*sy - sr*sp*cy];
end
