function eulerRates = eulerAngleKinematicsRHS(eulerAngles, bodyRates)
%EULERANGLEKINEMATICSRHS Zipfel Eq. (4.70), 3-2-1 yaw-pitch-roll kinematics.
%   eulerAngles = [yaw; pitch; roll] in radians.
%   bodyRates   = [p; q; r] in body coordinates (rad/s).
%   eulerRates  = [yawDot; pitchDot; rollDot].
    validateattributes(eulerAngles,{'numeric'},{'real','finite','vector','numel',3},mfilename,'eulerAngles');
    validateattributes(bodyRates,{'numeric'},{'real','finite','vector','numel',3},mfilename,'bodyRates');
    eulerAngles=eulerAngles(:); bodyRates=bodyRates(:);
    pitch=eulerAngles(2); roll=eulerAngles(3);
    cp=cos(pitch); sp=sin(roll); cr=cos(roll);
    if abs(cp)<1e-8
        error('EulerAngleKinematicsRHS:GimbalLock', ...
            'Euler-angle kinematics are singular near pitch = +/- pi/2.');
    end
    rollDot=bodyRates(1)+tan(pitch)*(sp*bodyRates(2)+cr*bodyRates(3));
    pitchDot=cr*bodyRates(2)-sp*bodyRates(3);
    yawDot=(sp*bodyRates(2)+cr*bodyRates(3))/cp;
    eulerRates=[yawDot;pitchDot;rollDot];
end
