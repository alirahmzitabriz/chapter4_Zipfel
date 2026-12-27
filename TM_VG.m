function T_VG = TM_VG(heading, flight_path)
%TM_VG Flight-path coordinates from geographic coordinates (Zipfel Eq. 3.25).
%   v_V = T_VG * v_G. ANGLES ARE IN RADIANS.

validateattributes(heading,     {'numeric'}, {'real','finite','scalar'});
validateattributes(flight_path, {'numeric'}, {'real','finite','scalar'});
ch = cos(heading); sh = sin(heading);
cg = cos(flight_path); sg = sin(flight_path);
T_VG = [cg*ch, cg*sh, -sg; ...
        -sh,   ch,     0;  ...
        sg*ch, sg*sh,  cg];
end
