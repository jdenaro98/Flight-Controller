function p_e = lla_to_ecef(lat_rad, lon_rad, alt_m)
%LLA_TO_ECEF WGS-84 geodetic (rad, rad, m above ellipsoid) to ECEF (m).
%#codegen
a = 6378137;
f = 1/298.257223563;
e2 = f*(2 - f);
sl = sin(lat_rad); cl = cos(lat_rad);
n = a/sqrt(1 - e2*sl^2);
p_e = [(n + alt_m)*cl*cos(lon_rad)
       (n + alt_m)*cl*sin(lon_rad)
       (n*(1 - e2) + alt_m)*sl];
end
