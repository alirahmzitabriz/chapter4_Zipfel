function T_AB = TM_AB(alpha_total, aero_roll)
%TM_AB Aeroballistic-wind coordinates from body coordinates (Zipfel Eq. 3.19).
%   Composed through R: T_AB = T_AR * T_RB.
%   This branch is for the missile/aeroballistic convention, not the F-4 aircraft.
%   ANGLES ARE IN RADIANS.

T_AB = ComposeFrameMatrices(TM_AR(alpha_total), TM_RB(aero_roll));
end
