function R_NB = quat_to_dcm(q_nb)
%QUAT_TO_DCM Rotation matrix R_NB from q_nb (Hamilton, scalar first).
%   v_n = R_NB * v_b is the same rotation as v_n = q_nb (x) v_b (x) q_nb*.
%   q_nb is normalized first, so a quaternion that has drifted slightly off
%   unit norm still gives an orthonormal matrix.
%#codegen
q = q_nb / sqrt(q_nb.'*q_nb);
w = q(1); x = q(2); y = q(3); z = q(4);
R_NB = [1 - 2*(y*y + z*z),     2*(x*y - w*z),     2*(x*z + w*y);
            2*(x*y + w*z), 1 - 2*(x*x + z*z),     2*(y*z - w*x);
            2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
