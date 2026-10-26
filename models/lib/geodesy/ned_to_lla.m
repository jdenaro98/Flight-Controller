function [lat_rad, lon_rad, alt_m] = ned_to_lla(pos_n, home)
%NED_TO_LLA Local NED position about home to WGS-84 geodetic (exact, not flat earth).
%   home: struct with lat_rad, lon_rad, alt_m (above the ellipsoid).
%   Goes through ECEF, so it is exact at any distance from home.
%#codegen
p_e = lla_to_ecef(home.lat_rad, home.lon_rad, home.alt_m) ...
    + r_en(home.lat_rad, home.lon_rad)*pos_n;
[lat_rad, lon_rad, alt_m] = ecef_to_lla(p_e);
end
