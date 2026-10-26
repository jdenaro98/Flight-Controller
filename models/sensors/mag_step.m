function mag = mag_step(t, truth, env, n, sp)
%MAG_STEP One magnetometer sample (QMC5883 on the GPS mast), ICD-001 MagSample.
%   Earth field rotated into the body, then into the sensor frame, residual
%   soft/hard iron (calibration is M7), white noise, range clip and
%   quantization, and back to body frame as the driver would.
%#codegen
B_b = quat_to_dcm(truth.q_nb).' * env.mag_n;
R_sb = sp.mag.R_b_s.';
m = sp.mag.soft_iron*(R_sb*B_b) + sp.mag.hard_iron_g + sp.mag.noise_g*n;
m = min(max(m, -sp.mag.range_g), sp.mag.range_g);
if sp.mag.lsb_g > 0
    m = sp.mag.lsb_g*round(m/sp.mag.lsb_g);
end
mag.t_us = uint64(round(t*1e6));
mag.field_b = single(sp.mag.R_b_s*m);
mag.valid = true;
mag.instance = uint8(0);
end
