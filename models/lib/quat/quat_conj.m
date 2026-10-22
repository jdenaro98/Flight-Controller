function qc = quat_conj(q)
%QUAT_CONJ Quaternion conjugate, scalar first [w; x; y; z].
%   For a unit quaternion this is the inverse rotation: quat_conj(q_nb) = q_bn.
%#codegen
qc = [q(1); -q(2); -q(3); -q(4)];
end
