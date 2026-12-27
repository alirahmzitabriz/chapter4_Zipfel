function T_GE = TM_GE(longitude, latitude)
%TM_GE Geographic coordinates from Earth coordinates (Zipfel Eq. 3.13).
%   Geographic axes: 1G north, 2G east, 3G toward Earth's center.
%   T_GE maps vector components from E to G: v_G = T_GE * v_E.
%   ANGLES ARE IN RADIANS.

validateattributes(longitude, {'numeric'}, {'real','finite','scalar'});
validateattributes(latitude,  {'numeric'}, {'real','finite','scalar','>=',-pi/2,'<=',pi/2});
sl = sin(longitude); cl = cos(longitude);
sp = sin(latitude);  cp = cos(latitude);
T_GE = [-sp*cl, -sp*sl,  cp; ...
        -sl,     cl,     0;  ...
        -cp*cl, -cp*sl, -sp];
end
