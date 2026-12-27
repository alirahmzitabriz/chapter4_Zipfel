function R_BA = rotationTensorFromTransformationMatrix(T_BA)
%ROTATIONTENSORFROMTRANSFORMATIONMATRIX Rotation tensor from coordinate TM.
%   For Zipfel's associated-coordinate convention, R_BA = T_BA.'.
    validateattributes(T_BA, {'numeric'}, {'real','finite','size',[3 3]}, mfilename, 'T_BA');
    tol = 1e-8;
    if norm(T_BA.'*T_BA-eye(3),'fro') > tol || abs(det(T_BA)-1) > tol
        error('rotationTensorFromTransformationMatrix:InvalidTM', ...
            'T_BA must be a proper orthogonal matrix (T_BA''*T_BA=I, det(T_BA)=+1).');
    end
    R_BA = T_BA.';
end
