function R = rotationTensorFromAxisAngle(n, gamma)
%ROTATIONTENSORFROMAXISANGLE Rotation tensor from unit axis and angle.
%   n must be a 3-element unit vector; gamma is in radians.
    validateattributes(n, {'numeric'}, {'real','finite','vector','numel',3}, mfilename, 'n');
    validateattributes(gamma, {'numeric'}, {'real','finite','scalar'}, mfilename, 'gamma');
    n = n(:);
    if abs(norm(n)-1) > 1e-10
        error('rotationTensorFromAxisAngle:NonUnitAxis','The rotation axis n must have unit norm.');
    end
    N = [0 -n(3) n(2); n(3) 0 -n(1); -n(2) n(1) 0];
    R = cos(gamma)*eye(3) + (1-cos(gamma))*(n*n.') + sin(gamma)*N;
end
