function T_LE = TM_LE(longitude0, latitude0)
%TM_LE Fixed local-level coordinates from Earth coordinates.
%   The local-level NED axes are fixed at the selected reference location
%   (e.g. launch point). This uses the same orientation construction as T_GE,
%   evaluated at the FIXED anchor longitude0/latitude0.
%   v_L = T_LE * v_E. ANGLES ARE IN RADIANS.

T_LE = TM_GE(longitude0, latitude0);
end
