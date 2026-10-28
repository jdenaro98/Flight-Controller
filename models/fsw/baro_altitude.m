function h = baro_altitude(pressure_pa, est)
%BARO_ALTITUDE ISA pressure altitude (m) from static pressure (Pa).
%#codegen
h = est.isa_T0/est.isa_lapse ...
    * (1 - (pressure_pa/est.isa_P0)^(est.isa_lapse*est.isa_R/est.g));
end
