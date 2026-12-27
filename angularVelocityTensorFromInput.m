function [Omega_BA, R_BA, D_A_R_BA, info] = angularVelocityTensorFromInput(method, state, rates, h)
%ANGULARVELOCITYTENSORFROMINPUT End-to-end orientation/rate to Omega pipeline.
    if nargin<3, error('Specify method, orientation state, and rates.'); end
    if nargin<4, h=[]; end
    args=localFactoryArgs(method,state);
    [R_BA,rInfo]=RotationTensorFactory(method,args{:});
    if isempty(h)
        [dR,dInfo]=RotationTensorDerivativeFactory(method,state,rates);
    else
        [dR,dInfo]=RotationTensorDerivativeFactory(method,state,rates,h);
    end
    % In coordinates associated with frame A, the rotational derivative reduces
    % to the ordinary component derivative: T_AA=I and dT_AA/dt=0.
    D_A_R_BA=rotationalTimeDerivativeTensor(R_BA,dR,eye(3),zeros(3),eye(3));
    [Omega_BA,oInfo]=angularVelocityTensor(R_BA,D_A_R_BA,rInfo.isApproximate);
    if nargout>3
        info=struct('method',rInfo.method,'isApproximate',rInfo.isApproximate || dInfo.isApproximate, ...
            'rotationInfo',rInfo,'derivativeInfo',dInfo,'angularVelocityInfo',oInfo);
    end
end

function args=localFactoryArgs(method,state)
    if isstring(method)&&isscalar(method), method=char(method); end
    key=lower(regexprep(strtrim(method),'[^a-zA-Z]',''));
    switch key
        case {'euler','eulerangles','quaternion','quat','smallangles','smallangle','transformationmatrix','transformation','dcm'}
            args={state};
        case 'axisangle'
            if ~isstruct(state)||~all(isfield(state,{'n','gamma'})), error('AxisAngle state must contain n and gamma.'); end
            args={state.n,state.gamma};
        otherwise, error('Unknown rotation input method "%s".',method);
    end
end
