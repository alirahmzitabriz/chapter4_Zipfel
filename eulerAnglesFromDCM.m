function [eulerAngles, info] = eulerAnglesFromDCM(T_BA)
%EULERANGLESFROMDCM Recover yaw-pitch-roll from Zipfel 3-2-1 DCM, Eq. (4.69).
%   Returns eulerAngles=[yaw; pitch; roll] in radians.
    validateattributes(T_BA,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_BA');
    if norm(T_BA.'*T_BA-eye(3),'fro')>1e-7 || abs(det(T_BA)-1)>1e-7
        error('T_BA must be a proper orthogonal direction-cosine matrix.');
    end
    pitch=asin(max(-1,min(1,-T_BA(1,3))));
    if abs(cos(pitch))<1e-8
        error('EulerAnglesFromDCM:GimbalLock','Yaw and roll are not separately identifiable at pitch = +/- pi/2.');
    end
    yaw=atan2(T_BA(1,2),T_BA(1,1));
    roll=atan2(T_BA(2,3),T_BA(3,3));
    eulerAngles=[yaw;pitch;roll];
    if nargout>1, info=struct('isNearGimbalLock',abs(cos(pitch))<1e-4); end
end
