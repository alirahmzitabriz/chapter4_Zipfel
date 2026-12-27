function T_SB = TM_SB(alpha)
%TM_SB Stability coordinates from body coordinates; inverse of T_BS.
%   v_S = T_SB * v_B. ANGLES ARE IN RADIANS.

T_SB = TM_BS(alpha).';
end
