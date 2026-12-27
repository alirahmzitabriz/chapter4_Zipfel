function omega_BA = angularVelocityVector(Omega_BA)
%ANGULARVELOCITYVECTOR Extract [p;q;r] from skew tensor, Zipfel Eq. (4.50).
    validateattributes(Omega_BA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'Omega_BA');
    scale=max(1,norm(Omega_BA,'fro'));
    if norm(Omega_BA+Omega_BA.','fro')>1e-8*scale
        error('Omega_BA must be skew-symmetric.');
    end
    omega_BA=[Omega_BA(3,2);Omega_BA(1,3);Omega_BA(2,1)];
end
