function T_RA = TM_RA(alpha_total)
%TM_RA Missile aeroballistic coordinates from aeroballistic-wind coordinates.
%   v_R = T_RA * v_A. This is Zipfel's total-angle-of-attack rotation.
%   ANGLES ARE IN RADIANS.

validateattributes(alpha_total, {'numeric'}, {'real','finite','scalar'});
c = cos(alpha_total); s = sin(alpha_total);
T_RA = [c 0 -s; 0 1 0; s 0 c];
end
