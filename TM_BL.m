function T_BL = TM_BL(yaw, pitch, roll)
%TM_BL Body coordinates from fixed local-level coordinates (Zipfel Eq. 3.28).
%   Under the local-level flat-Earth assumption, the same Euler-angle form
%   as T_BG is used: v_B = T_BL * v_L. ANGLES ARE IN RADIANS.

T_BL = TM_BG(yaw, pitch, roll);
end
