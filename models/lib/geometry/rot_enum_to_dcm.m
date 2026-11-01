function R = rot_enum_to_dcm(name)
%ROT_ENUM_TO_DCM Rotation matrix for a mounting-rotation name (ICD-005 board.*_rot).
%   R = rot_enum_to_dcm('ROT_NONE' | 'ROT_YAW_90' | 'ROT_ROLL_180_YAW_270' | ...)
%   Names are ROT_NONE or any of ROLL_<deg>, PITCH_<deg>, YAW_<deg> in that
%   order, like PX4/ArduPilot. R maps the rotated part's axes into the parent
%   frame: v_parent = R * v_part, with R = Rz(yaw)*Ry(pitch)*Rx(roll). So a board
%   mounted turned 90 deg clockwise (viewed from above) is ROT_YAW_90 and its x
%   axis points along body +y. Used by the params scripts (not codegen).
ang = struct('ROLL', 0, 'PITCH', 0, 'YAW', 0);
tok = regexp(upper(name), '(ROLL|PITCH|YAW)_(\d+)', 'tokens');
if ~strcmpi(name, 'ROT_NONE') && isempty(tok)
    error('rot_enum_to_dcm:name', 'Unknown rotation ''%s''.', name);
end
for k = 1:numel(tok)
    ang.(tok{k}{1}) = str2double(tok{k}{2});
end
r = deg2rad(ang.ROLL); p = deg2rad(ang.PITCH); y = deg2rad(ang.YAW);
Rx = [1 0 0; 0 cos(r) -sin(r); 0 sin(r) cos(r)];
Ry = [cos(p) 0 sin(p); 0 1 0; -sin(p) 0 cos(p)];
Rz = [cos(y) -sin(y) 0; sin(y) cos(y) 0; 0 0 1];
R = Rz*Ry*Rx;
% Clean up the 90-degree cases so ROT_YAW_90 is exactly [0 -1 0; 1 0 0; 0 0 1].
R(abs(R) < 1e-15) = 0;
end
