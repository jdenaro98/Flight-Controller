function [rho, pressure_pa, temp_k] = isa_troposphere(h_msl, isa, delta_isa_k, g)
%ISA_TROPOSPHERE Air density, pressure and temperature, ISA troposphere + dT.
%   h_msl: altitude above mean sea level (m, valid to 11 km). isa: struct with
%   T0 (K), P0 (Pa), lapse (K/m), R (J/(kg*K)). delta_isa_k: temperature
%   offset from standard (K), e.g. +20 for a hot day. g: m/s^2.
%
%   ISA+dT convention: pressure follows the standard profile (pressure
%   altitude is unchanged), temperature is the standard value plus dT, and
%   density comes from the gas law with the actual temperature:
%     T_isa = T0 - lapse*h,  P = P0*(T_isa/T0)^(g/(lapse*R))
%     T = T_isa + dT,        rho = P/(R*T)
%   Element-wise, so h_msl can be a vector. Shared by plant_environment and
%   the tests.
%#codegen
t_isa = isa.T0 - isa.lapse*h_msl;
pressure_pa = isa.P0 * (t_isa/isa.T0).^(g/(isa.lapse*isa.R));
temp_k = t_isa + delta_isa_k;
rho = pressure_pa ./ (isa.R*temp_k);
end
