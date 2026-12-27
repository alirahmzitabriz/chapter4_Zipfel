function result_CA = angularVelocityComposition(result_CB, result_BA)
%ANGULARVELOCITYCOMPOSITION Compose angular velocities, Zipfel Eqs. (4.58)-(4.59).
%   Accepts either two 3x3 skew tensors or two 3x1 angular-velocity vectors.
%   Inputs must be expressed in the same coordinate system.
    validateattributes(result_CB,{'numeric'},{'real','finite'},mfilename,'result_CB');
    validateattributes(result_BA,{'numeric'},{'real','finite'},mfilename,'result_BA');
    if isequal(size(result_CB),[3 3]) && isequal(size(result_BA),[3 3])
        if norm(result_CB+result_CB.','fro')>1e-8*max(1,norm(result_CB,'fro')) || ...
           norm(result_BA+result_BA.','fro')>1e-8*max(1,norm(result_BA,'fro'))
            error('Both tensor inputs must be skew-symmetric.');
        end
        result_CA=result_CB+result_BA;
    elseif isvector(result_CB) && numel(result_CB)==3 && isvector(result_BA) && numel(result_BA)==3
        result_CA=result_CB(:)+result_BA(:);
    else
        error('Inputs must both be 3x3 skew tensors or both be 3-element vectors.');
    end
end
