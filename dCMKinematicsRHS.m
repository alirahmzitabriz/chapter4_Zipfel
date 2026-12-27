function [dT, dR] = dCMKinematicsRHS(T_BI, omega_BI_B)
%DCMKINEMATICSRHS DCM kinematics for body rates expressed in body axes.
%   T_BI maps inertial components to body components: v_B=T_BI*v_I.
%   R_BI=T_BI.' maps body components to inertial components.
%   omega_BI_B=[p;q;r] is the angular velocity of B relative to I,
%   expressed in B coordinates (rad/s).
%
%   Consistent kinematic equations:
%       dT_BI/dt = -[omega_BI_B]x * T_BI
%       dR_BI/dt =  R_BI * [omega_BI_B]x
%
%   This sign convention is consistent with the scalar-first quaternion
%   convention used by quaternionKinematicsRHS and eulerAnglesToQuaternion.
    validateattributes(T_BI,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_BI');
    validateattributes(omega_BI_B,{'numeric'},{'real','finite','vector','numel',3},mfilename,'omega_BI_B');
    if norm(T_BI.'*T_BI-eye(3),'fro')>1e-7 || abs(det(T_BI)-1)>1e-7
        error('dCMKinematicsRHS:InvalidDCM','T_BI must be a proper orthogonal DCM.');
    end
    w=omega_BI_B(:); p=w(1); q=w(2); r=w(3);
    OmegaB=[0 -r q; r 0 -p; -q p 0];
    dT=-OmegaB*T_BI;
    R_BI=T_BI.';
    dR=R_BI*OmegaB;
end
