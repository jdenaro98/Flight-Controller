function sp = sensor_params_derive(sp)
%SENSOR_PARAMS_DERIVE Fill the numeric fields sensor_models reads from the editable ones.
%   Turns the rotation names into matrices and the AAF bandwidth into filter
%   coefficients, and removes the char fields (Simulink parameters must be
%   numeric). Call it again after changing a rotation name, imu.odr_hz or
%   imu.aaf_hz on a copy from sensor_params(); sensor_params() calls it.
%
%   sp.imu.R_b_s, sp.mag.R_b_s: sensor -> body (v_b = R_b_s * v_s)
%   sp.imu.aaf_b, aaf_a: [b0 b1 b2], [1 a1 a2] at the ODR
%   sp.imu.aaf_delay_s: AAF group delay at DC
if isfield(sp.board, 'rot_b_brd')
    sp.board.R_b_brd = rot_enum_to_dcm(sp.board.rot_b_brd);
    sp.board = rmfield(sp.board, 'rot_b_brd');
end
if isfield(sp.imu, 'rot')
    sp.imu.R_brd_s = rot_enum_to_dcm(sp.imu.rot);
    sp.imu = rmfield(sp.imu, 'rot');
end
if isfield(sp.mag, 'rot')
    % The mag sits on the GPS mast, not on the board: its rotation is
    % relative to the body directly.
    sp.mag.R_b_s = rot_enum_to_dcm(sp.mag.rot);
    sp.mag = rmfield(sp.mag, 'rot');
end
sp.imu.R_b_s = sp.board.R_b_brd*sp.imu.R_brd_s;
sp.imu.decimation = sp.imu.odr_hz/sp.imu.out_hz;

% 2nd-order Butterworth low-pass by the bilinear transform, prewarped to aaf_hz.
k = tan(pi*sp.imu.aaf_hz/sp.imu.odr_hz);
n = 1/(1 + sqrt(2)*k + k^2);
b0 = k^2*n;
sp.imu.aaf_b = [b0 2*b0 b0];
sp.imu.aaf_a = [1 2*(k^2 - 1)*n (1 - sqrt(2)*k + k^2)*n];
% DC group delay = (mean index of b) - (mean index of a), in samples.
idx = 0:2;
d = sum(idx.*sp.imu.aaf_b)/sum(sp.imu.aaf_b) - sum(idx.*sp.imu.aaf_a)/sum(sp.imu.aaf_a);
sp.imu.aaf_delay_s = sp.imu.aaf_enable*d/sp.imu.odr_hz;
end
