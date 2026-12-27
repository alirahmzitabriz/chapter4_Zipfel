function [R, epsilon_R, epsilon_r] = rotationTensorFromSmallAngles(delta_angle)
%ROTATIONTENSORFROMSMALLANGLES First-order small-rotation approximation.
%   delta_angle = [delta_phi; delta_theta; delta_psi] in radians.
%   R = I + epsilon_R is approximate and is not exactly orthogonal in general.
    validateattributes(delta_angle, {'numeric'}, {'real','finite','vector','numel',3}, mfilename, 'delta_angle');
    delta_angle = delta_angle(:);
    delta_phi=delta_angle(1); delta_theta=delta_angle(2); delta_psi=delta_angle(3);
    epsilon_r = delta_angle;
    epsilon_R = [0 -delta_psi delta_theta; delta_psi 0 -delta_phi; -delta_theta delta_phi 0];
    R = eye(3) + epsilon_R;
end
