function T_EI = TM_EI(xi)
%TM_EI Earth coordinates from inertial coordinates (Zipfel Eq. 3.12).
%   T_EI maps vector components from I to E: v_E = T_EI * v_I.
%   ANGLES ARE IN RADIANS.

validateattributes(xi, {'numeric'}, {'real','finite','scalar'});
c = cos(xi); s = sin(xi);
% Sign convention follows Zipfel Eq. (3.12). This corrects the reversed
% off-diagonal signs in the uploaded CoordinateLib.py implementation.
T_EI = [c s 0; -s c 0; 0 0 1];
end
