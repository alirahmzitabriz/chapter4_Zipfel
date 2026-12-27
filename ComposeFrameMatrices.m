function T_result = ComposeFrameMatrices(varargin)
%COMPOSEFRAMEMATRICES Compose coordinate transformation matrices.
%   T_CA = ComposeFrameMatrices(T_CB,T_BA) gives T_CA = T_CB*T_BA.
%   For several steps, supply matrices in right-to-left vector action order:
%       T_DA = ComposeFrameMatrices(T_DC,T_CB,T_BA).

if nargin < 1
    error('ComposeFrameMatrices:NoInput', 'Supply at least one 3x3 matrix.');
end
T_result = eye(3);
for k = 1:nargin
    T = varargin{k};
    validateattributes(T, {'numeric'}, {'real','finite','size',[3 3]});
    T_result = T_result * T;
end
end
