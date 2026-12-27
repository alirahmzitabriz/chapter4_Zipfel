function T_AR = TM_AR(alpha_total)
%TM_AR Aeroballistic-wind coordinates from aeroballistic coordinates; inverse of T_RA.
%   v_A = T_AR * v_R. ANGLES ARE IN RADIANS.

T_AR = TM_RA(alpha_total).';
end
