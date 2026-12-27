function R = rotationTensorFromQuaternion(q)
%ROTATIONTENSORFROMQUATERNION Rotation tensor from scalar-first unit quaternion.
%   q = [q0;q1;q2;q3].
    validateattributes(q, {'numeric'}, {'real','finite','vector','numel',4}, mfilename, 'q');
    q = q(:);
    if abs(norm(q)-1) > 1e-10
        error('rotationTensorFromQuaternion:NonUnitQuaternion','Quaternion q must have unit norm.');
    end
    q0=q(1); q1=q(2); q2=q(3); q3=q(4);
    R = [q0^2+q1^2-q2^2-q3^2, 2*(q1*q2-q0*q3),       2*(q1*q3+q0*q2); ...
         2*(q1*q2+q0*q3),       q0^2-q1^2+q2^2-q3^2, 2*(q2*q3-q0*q1); ...
         2*(q1*q3-q0*q2),       2*(q2*q3+q0*q1),       q0^2-q1^2-q2^2+q3^2];
end
