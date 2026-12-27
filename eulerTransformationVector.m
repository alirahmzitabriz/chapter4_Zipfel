function D_A_x = eulerTransformationVector(D_B_x, Omega_BA, x)
%EULERTRANSFORMATIONVECTOR Zipfel Euler transformation, Eq. (4.51).
%   D_A x = D_B x + Omega_BA*x. All quantities must be expressed in the
%   same coordinate system.
    validateattributes(D_B_x,{'numeric'},{'real','finite','vector','numel',3},mfilename,'D_B_x'); D_B_x=D_B_x(:);
    validateattributes(x,{'numeric'},{'real','finite','vector','numel',3},mfilename,'x'); x=x(:);
    validateattributes(Omega_BA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'Omega_BA');
    if norm(Omega_BA+Omega_BA.','fro')>1e-8*max(1,norm(Omega_BA,'fro'))
        error('Omega_BA must be skew-symmetric.');
    end
    D_A_x=D_B_x+Omega_BA*x;
end
