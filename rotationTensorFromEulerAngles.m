function R_BG = rotationTensorFromEulerAngles(yaw, pitch, roll)
%ROTATIONTENSORFROMEULERANGLES Rotation tensor from 3-2-1 yaw-pitch-roll.
%   Angles are in radians. Uses the user's Chapter 3 EulerTM function.
    validateattributes(yaw,   {'numeric'}, {'real','finite','scalar'}, mfilename, 'yaw');
    validateattributes(pitch, {'numeric'}, {'real','finite','scalar'}, mfilename, 'pitch');
    validateattributes(roll,  {'numeric'}, {'real','finite','scalar'}, mfilename, 'roll');
    if exist('EulerTM','file') ~= 2
        error('rotationTensorFromEulerAngles:MissingEulerTM', ...
            'EulerTM.m was not found. Add the Chapter 3 folder containing EulerTM.m and TM_BG.m.');
    end
    T_BG = EulerTM(yaw, pitch, roll);
    validateattributes(T_BG, {'numeric'}, {'real','finite','size',[3 3]}, mfilename, 'T_BG');
    R_BG = T_BG.';
end
