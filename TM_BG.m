function T_BG = TM_BG(yaw, pitch, roll)
%TM_BG Body coordinates from geographic coordinates (Zipfel Eq. 3.14).
%   v_B = T_BG * v_G. Rotation sequence: yaw, pitch, roll as defined by Zipfel.
%   ANGLES ARE IN RADIANS.

validateattributes(yaw,   {'numeric'}, {'real','finite','scalar'});
validateattributes(pitch, {'numeric'}, {'real','finite','scalar'});
validateattributes(roll,  {'numeric'}, {'real','finite','scalar'});

cy = cos(yaw);   sy = sin(yaw);
cp = cos(pitch); sp = sin(pitch);
cr = cos(roll);  sr = sin(roll);

T_BG = [cp*cy,                  cp*sy,                 -sp; ...
        sr*sp*cy-cr*sy,          sr*sp*sy+cr*cy,         sr*cp; ...
        cr*sp*cy+sr*sy,          cr*sp*sy-sr*cy,         cr*cp];
end
