function [baro, drift] = baro_step(t, env, n_noise, n_drift, drift, sp)
%BARO_STEP One barometer sample (BMP388), ICD-001 BaroSample.
%   Static pressure plus temperature coefficient of offset, slow
%   Gauss-Markov drift and white noise. drift is the state, carried by a
%   Unit Delay in the model. With sp.baro.enabled false (no baro fitted) the
%   message is all zeros with valid = false.
%#codegen
phi = exp(-1/(sp.baro.rate_hz*sp.baro.drift_tau_s));
p = env.pressure_pa + sp.baro.tco_pa_per_k*(env.temp_k - sp.baro.t_ref_k) ...
    + drift + sp.baro.noise_pa*n_noise;
drift = phi*drift + sp.baro.drift_pa*sqrt(1 - phi^2)*n_drift;

baro.t_us = uint64(round(t*1e6));
baro.pressure_pa = single(0);
baro.temp_c = single(0);
baro.valid = false;
if sp.baro.enabled
    baro.pressure_pa = single(p);
    baro.temp_c = single(env.temp_k - 273.15);
    baro.valid = true;
end
end
