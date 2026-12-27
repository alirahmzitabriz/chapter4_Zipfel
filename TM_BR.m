function T_BR = TM_BR(aero_roll)
%TM_BR Body coordinates from missile aeroballistic coordinates (Zipfel Sec. 3.2.2.5).
%   v_B = T_BR * v_R. ANGLES ARE IN RADIANS.

validateattributes(aero_roll, {'numeric'}, {'real','finite','scalar'});
c = cos(aero_roll); s = sin(aero_roll);
T_BR = [1 0 0; 0 c s; 0 -s c];
end
