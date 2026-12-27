function D_A_x_D = rotationalTimeDerivativeVector(x_C, dx_dt_C, T_CA, dT_CA, T_DC)
%ROTATIONALTIMEDERIVATIVEVECTOR Zipfel Eq. (4.36) plus vector transformation.
%   D_A x expressed in D = T_DC*(dx_C/dt + (-dT_CA*T_CA.')*x_C).
    validateattributes(x_C,{'numeric'},{'real','finite','vector','numel',3},mfilename,'x_C'); x_C=x_C(:);
    validateattributes(dx_dt_C,{'numeric'},{'real','finite','vector','numel',3},mfilename,'dx_dt_C'); dx_dt_C=dx_dt_C(:);
    validateattributes(T_CA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_CA');
    validateattributes(dT_CA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'dT_CA');
    validateattributes(T_DC,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_DC');
    if ~CheckRotationMatrix(T_CA,1e-7) || ~CheckRotationMatrix(T_DC,1e-7)
        error('Both transformations must be proper rotations.');
    end
    if norm(dT_CA*T_CA.'+T_CA*dT_CA.','fro')>1e-7*max(1,norm(dT_CA,'fro'))
        error('dT_CA violates the rotation tangent condition.');
    end
    D_A_x_C=dx_dt_C + (-dT_CA*T_CA.')*x_C;
    D_A_x_D=T_DC*D_A_x_C;
end
