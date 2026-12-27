function D_A_X_D = rotationalTimeDerivativeTensor(X_C, dX_dt_C, T_CA, dT_CA, T_DC)
%ROTATIONALTIMEderivATIVETENSOR Zipfel Eq. (4.37), expressed in D.
%   K_CA = (-dT_CA*T_CA.'). The right-hand correction is X_C*K_CA.' .
%   D_A X_C = dX_C/dt + K_CA*X_C + X_C*K_CA.'
%   D_A X_D = T_DC*(D_A X_C)*T_DC.'
    validateattributes(X_C,{'numeric'},{'real','finite','size',[3 3]},mfilename,'X_C');
    validateattributes(dX_dt_C,{'numeric'},{'real','finite','size',[3 3]},mfilename,'dX_dt_C');
    validateattributes(T_CA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_CA');
    validateattributes(dT_CA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'dT_CA');
    validateattributes(T_DC,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_DC');
    if ~CheckRotationMatrix(T_CA,1e-7) || ~CheckRotationMatrix(T_DC,1e-7)
        error('Both transformations must be proper rotations.');
    end
    if norm(dT_CA*T_CA.'+T_CA*dT_CA.','fro')>1e-7*max(1,norm(dT_CA,'fro'))
        error('dT_CA violates the rotation tangent condition.');
    end
    K_CA=(-dT_CA*T_CA.');
    D_A_X_C=dX_dt_C + K_CA*X_C + X_C*K_CA.';
    D_A_X_D=T_DC*D_A_X_C*T_DC.';
end
