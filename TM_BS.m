function T_BS = TM_BS(alpha)
%TM_BS Body coordinates from stability coordinates (Zipfel Sec. 3.2.2.5).
%   v_B = T_BS * v_S. The matrix is a rotation about axis 2 by angle alpha.
%   ANGLES ARE IN RADIANS.

validateattributes(alpha, {'numeric'}, {'real','finite','scalar'});
c = cos(alpha); s = sin(alpha);
T_BS = [c 0 -s; 0 1 0; s 0 c];
end
