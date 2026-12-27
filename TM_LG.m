function T_LG = TM_LG(longitude0, latitude0, longitude, latitude)
%TM_LG Fixed local-level coordinates from current geographic coordinates.
%   The fixed L axes are anchored at (longitude0,latitude0), while G is
%   evaluated at the current (longitude,latitude). Thus:
%       T_LG = T_LE(anchor) * T_EG(current)
%   where T_EG = transpose(T_GE). All angles are in radians.

T_LG = ComposeFrameMatrices(TM_LE(longitude0, latitude0), ...
                            TM_GE(longitude, latitude).');
end
