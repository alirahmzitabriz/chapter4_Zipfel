function [Omega_BA, info] = angularVelocityTensor(R_BA, D_A_R_BA, isApproximate)
%ANGULARVELOCITYTENSOR Zipfel Eq. (4.47): Omega_BA=(D_A R_BA)*inv(R_BA).
%   R_BA and D_A_R_BA must be coordinated in the same system. The function
%   projects numerical residuals onto the skew-symmetric part (Eq. 4.50).
    if nargin<2, error('Specify R_BA and D_A_R_BA.'); end
    if nargin<3 || isempty(isApproximate), isApproximate=false; end
    validateattributes(R_BA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'R_BA');
    validateattributes(D_A_R_BA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'D_A_R_BA');
    validateattributes(isApproximate,{'logical','numeric'},{'scalar'},mfilename,'isApproximate');
    if rcond(R_BA)<1e-12, error('R_BA is singular or ill-conditioned.'); end
    if ~logical(isApproximate)
        if norm(R_BA.'*R_BA-eye(3),'fro')>1e-7 || abs(det(R_BA)-1)>1e-7
            error('R_BA must be a proper orthogonal rotation tensor.');
        end
    end
    OmegaRaw=D_A_R_BA/R_BA;
    residual=norm(OmegaRaw+OmegaRaw.','fro');
    if residual>1e-6*max(1,norm(OmegaRaw,'fro')) && ~logical(isApproximate)
        warning('angularVelocityTensor:NonSkewDerivative','Large symmetric residual; check derivative and frame conventions.');
    end
    Omega_BA=0.5*(OmegaRaw-OmegaRaw.');
    if nargout>1
        info=struct('isApproximate',logical(isApproximate), ...
            'skewResidualBeforeProjection',residual, ...
            'skewResidualAfterProjection',norm(Omega_BA+Omega_BA.','fro'), ...
            'usedSkewProjection',true);
    end
end
