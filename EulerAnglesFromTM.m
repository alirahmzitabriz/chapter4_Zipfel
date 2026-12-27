function angles = EulerAnglesFromTM(T_BG)
%EULERANGLESFROMTM Recover [yaw; pitch; roll] from Zipfel's T_BG matrix.
%   angles = [yaw; pitch; roll], in radians.
%   The decomposition is singular at pitch = +/- pi/2; this function reports
%   that condition instead of returning misleading independent yaw/roll values.

validateattributes(T_BG, {'numeric'}, {'real','finite','size',[3 3]});
[ok, metrics] = CheckRotationMatrix(T_BG, 1e-8);
if ~ok
    error('EulerAnglesFromTM:NotRotationMatrix', ...
        'Input is not a proper rotation matrix (orthogonality error %.3g, det %.12g).', ...
        metrics.orthogonalityError, metrics.determinant);
end

pitch = asin(max(-1, min(1, -T_BG(1,3))));
if abs(cos(pitch)) < 1e-8
    error('EulerAnglesFromTM:GimbalLock', ...
        'Euler-angle extraction is singular when pitch is +/−pi/2.');
end
yaw  = atan2(T_BG(1,2), T_BG(1,1));
roll = atan2(T_BG(2,3), T_BG(3,3));
angles = [yaw; pitch; roll];
end
