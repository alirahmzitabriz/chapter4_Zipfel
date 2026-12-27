function [R, info] = RotationTensorInput()
%ROTATIONTENSORINPUT Interactive Command Window interface for rotation tensor.
    fprintf('\nROTATION TENSOR INPUT\n1 Euler angles\n2 Axis-angle\n3 Quaternion\n4 Small angles\n5 Transformation matrix\n');
    c=input('Select method (1-5): ');
    validateattributes(c,{'numeric'},{'real','finite','scalar','integer','>=',1,'<=',5});
    switch c
        case 1
            Rargs={input('Yaw (rad): '),input('Pitch (rad): '),input('Roll (rad): ')}; method='Euler';
        case 2
            Rargs={input('Unit axis n=[n1;n2;n3]: '),input('Angle gamma (rad): ')}; method='AxisAngle';
        case 3
            Rargs={input('Quaternion q=[q0;q1;q2;q3] (scalar first): ')}; method='Quaternion';
        case 4
            Rargs={input('Small-angle vector [dphi;dtheta;dpsi] (rad): ')}; method='SmallAngles';
        case 5
            Rargs={input('Transformation matrix T_BA: ')}; method='TransformationMatrix';
    end
    [R,info]=RotationTensorFactory(method,Rargs{:});
    fprintf('\nR =\n'); disp(R);
    if info.isApproximate, warning('The small-angle result is a first-order approximation.'); end
end
