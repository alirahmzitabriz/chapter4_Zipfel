function [Omega_BA, R_BA, D_A_R_BA, info] = AngularVelocityInput()
%ANGULARVELOCITYINPUT Interactive orientation and orientation-rate input.
    fprintf('\nANGULAR VELOCITY INPUT\n1 Euler angles\n2 Axis-angle\n3 Quaternion\n4 Small angles\n5 Transformation matrix\n');
    c=input('Select method (1-5): ');
    validateattributes(c,{'numeric'},{'real','finite','scalar','integer','>=',1,'<=',5});
    switch c
        case 1
            state=[input('Yaw (rad): ');input('Pitch (rad): ');input('Roll (rad): ')];
            rates=[input('Yaw rate (rad/s): ');input('Pitch rate (rad/s): ');input('Roll rate (rad/s): ')]; method='Euler';
        case 2
            state=struct('n',input('Unit axis n: '),'gamma',input('Angle gamma (rad): '));
            rates=struct('nDot',input('Axis derivative nDot: '),'gammaDot',input('Angle rate gammaDot (rad/s): ')); method='AxisAngle';
        case 3
            state=input('Quaternion q=[q0;q1;q2;q3]: '); rates=input('Quaternion derivative qDot: '); method='Quaternion';
        case 4
            state=input('Small-angle vector [dphi;dtheta;dpsi] (rad): '); rates=input('Small-angle rate: '); method='SmallAngles';
        case 5
            state=input('Transformation matrix T_BA: '); rates=input('Derivative dT_BA/dt: '); method='TransformationMatrix';
    end
    [Omega_BA,R_BA,D_A_R_BA,info]=angularVelocityTensorFromInput(method,state,rates);
    fprintf('\nR_BA =\n'); disp(R_BA); fprintf('D_A_R_BA =\n'); disp(D_A_R_BA); fprintf('Omega_BA =\n'); disp(Omega_BA);
    if info.isApproximate, warning('Result uses the first-order small-angle approximation.'); end
end
