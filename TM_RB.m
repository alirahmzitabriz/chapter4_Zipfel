function T_RB = TM_RB(aero_roll)
%TM_RB Missile aeroballistic coordinates from body coordinates; inverse of T_BR.
%   v_R = T_RB * v_B. ANGLES ARE IN RADIANS.

T_RB = TM_BR(aero_roll).';
end
