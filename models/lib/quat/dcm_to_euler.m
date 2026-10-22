function euler = dcm_to_euler(R_NB)
%DCM_TO_EULER ZYX Euler angles [roll; pitch; yaw] in rad from R_NB.
%   R_NB = Rz(yaw)*Ry(pitch)*Rx(roll). Display and logging only (ICD-000).
%#codegen
roll  = atan2(R_NB(3,2), R_NB(3,3));
pitch = -asin(min(max(R_NB(3,1), -1), 1));
yaw   = atan2(R_NB(2,1), R_NB(1,1));
euler = [roll; pitch; yaw];
end
