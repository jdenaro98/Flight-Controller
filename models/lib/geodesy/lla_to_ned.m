function pos_n = lla_to_ned(lat_rad, lon_rad, alt_m, home)
%LLA_TO_NED WGS-84 geodetic to local NED position about home (exact).
%   Inverse of ned_to_lla. home: struct with lat_rad, lon_rad, alt_m.
%#codegen
d_e = lla_to_ecef(lat_rad, lon_rad, alt_m) ...
    - lla_to_ecef(home.lat_rad, home.lon_rad, home.alt_m);
pos_n = r_en(home.lat_rad, home.lon_rad).' * d_e;
end
