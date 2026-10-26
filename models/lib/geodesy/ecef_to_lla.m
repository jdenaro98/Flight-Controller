function [lat_rad, lon_rad, alt_m] = ecef_to_lla(p_e)
%ECEF_TO_LLA ECEF (m) to WGS-84 geodetic (rad, rad, m above ellipsoid).
%   Fixed-point iteration on latitude; 6 iterations converge to well under a
%   millimeter anywhere a multirotor flies (it is singular only at the poles).
%#codegen
a = 6378137;
f = 1/298.257223563;
e2 = f*(2 - f);
x = p_e(1); y = p_e(2); z = p_e(3);
p = sqrt(x^2 + y^2);
lon_rad = atan2(y, x);
lat_rad = atan2(z, p*(1 - e2));
alt_m = 0;
for k = 1:6
    sl = sin(lat_rad);
    n = a/sqrt(1 - e2*sl^2);
    alt_m = p/cos(lat_rad) - n;
    lat_rad = atan2(z, p*(1 - e2*n/(n + alt_m)));
end
end
