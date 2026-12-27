function [isProperRotation, metrics] = CheckRotationMatrix(R, tolerance)
%CHECKROTATIONMATRIX Check orthogonality and det(+1) of a 3x3 rotation matrix.
%   [ok,metrics] = CheckRotationMatrix(R) uses tolerance 1e-10.
%   metrics fields: orthogonalityError, determinant, determinantError, finite.

if nargin < 2 || isempty(tolerance)
    tolerance = 1e-10;
end
validateattributes(R, {'numeric'}, {'real','size',[3 3]});
validateattributes(tolerance, {'numeric'}, {'real','finite','scalar','positive'});

finiteFlag = all(isfinite(R(:)));
if finiteFlag
    orthErr = norm(R.'*R - eye(3), 'fro');
    detR = det(R);
    detErr = abs(detR - 1);
else
    orthErr = Inf;
    detR = NaN;
    detErr = Inf;
end

metrics = struct('orthogonalityError', orthErr, ...
                 'determinant', detR, ...
                 'determinantError', detErr, ...
                 'finite', finiteFlag);
isProperRotation = finiteFlag && orthErr <= tolerance && detErr <= tolerance;
end
