function DA = eulerTransformationTensor(DB,Omega,X)
% Rank-two transport theorem, derived from Zipfel 4.37 and 4.51.
validateattributes(DB,{'numeric'},{'real','finite','size',[3 3]});
validateattributes(X,{'numeric'},{'real','finite','size',[3 3]});
angularVelocityVector(Omega); % validates skew symmetry
DA=DB+Omega*X-X*Omega;
end
