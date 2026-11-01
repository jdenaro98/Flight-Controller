function R_EN = r_en(lat_rad, lon_rad)
%R_EN Rotation from local NED at (lat, lon) to ECEF: v_e = R_EN * v_n.
%   Columns are the North, East and Down unit vectors in ECEF.
%#codegen
sl = sin(lat_rad); cl = cos(lat_rad);
so = sin(lon_rad); co = cos(lon_rad);
R_EN = [-sl*co, -so, -cl*co
        -sl*so,  co, -cl*so
         cl,     0,  -sl];
end
