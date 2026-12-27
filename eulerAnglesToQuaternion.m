function q = eulerAnglesToQuaternion(yaw, pitch, roll)
%EULERANGLESTOQUATERNION Zipfel Eq. (4.78), scalar-first quaternion.
%   Accept either three scalars or one vector [yaw;pitch;roll] (radians).
    if nargin==1
        a=yaw; validateattributes(a,{'numeric'},{'real','finite','vector','numel',3}); a=a(:);
        yaw=a(1); pitch=a(2); roll=a(3);
    elseif nargin==3
        validateattributes(yaw,{'numeric'},{'real','finite','scalar'});
        validateattributes(pitch,{'numeric'},{'real','finite','scalar'});
        validateattributes(roll,{'numeric'},{'real','finite','scalar'});
    else
        error('Use eulerAnglesToQuaternion([yaw;pitch;roll]) or eulerAnglesToQuaternion(yaw,pitch,roll).');
    end
    cy=cos(yaw/2); sy=sin(yaw/2);
    cp=cos(pitch/2); sp=sin(pitch/2);
    cr=cos(roll/2); sr=sin(roll/2);
    q=[cy*cp*cr+sy*sp*sr; ...
       cy*cp*sr-sy*sp*cr; ...
       cy*sp*cr+sy*cp*sr; ...
       sy*cp*cr-cy*sp*sr];
    q=q/norm(q);
end
