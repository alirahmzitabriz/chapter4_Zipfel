function T_IH = TM_IH(epsilon)
%TM_IH Inertial coordinates from heliocentric coordinates (Zipfel Eq. 3.11 transpose).
%   T_IH maps vector components from H to I: v_I = T_IH * v_H.
%   ANGLES ARE IN RADIANS.

validateattributes(epsilon, {'numeric'}, {'real','finite','scalar'});
c = cos(epsilon); s = sin(epsilon);
T_IH = [1 0 0; 0 c -s; 0 s c];
end
