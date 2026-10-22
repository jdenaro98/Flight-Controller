function r = quat_mul(p, q)
%QUAT_MUL Hamilton product r = p (x) q, scalar first [w; x; y; z].
%#codegen
pw = p(1); pv = [p(2); p(3); p(4)];
qw = q(1); qv = [q(2); q(3); q(4)];
r = [pw*qw - pv.'*qv;
     pw*qv + qw*pv + cross(pv, qv)];
end
