function T_WS = TM_WS(beta)
%TM_WS Aircraft-wind coordinates from stability coordinates (Zipfel Sec. 3.2.2.5).
%   v_W = T_WS * v_S. This is the sideslip-angle transformation.
%   ANGLES ARE IN RADIANS.

validateattributes(beta, {'numeric'}, {'real','finite','scalar'});
c = cos(beta); s = sin(beta);
T_WS = [c s 0; -s c 0; 0 0 1];
end
