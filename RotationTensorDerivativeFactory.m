function [dR_dt, info] = RotationTensorDerivativeFactory(method, state, rates, h)
%ROTATIONTENSORDERIVATIVEFACTORY Calculate dR/dt for a chosen orientation input.
% Euler: state=[yaw;pitch;roll], rates=[yawdot;pitchdot;rolldot].
% AxisAngle: state=struct('n',n,'gamma',gamma), rates=struct('nDot',nDot,'gammaDot',gammaDot).
% Quaternion: state=q scalar-first, rates=qDot.
% SmallAngles: state=deltaAngle, rates=deltaAngleDot.
% TransformationMatrix: state=T_BA, rates=dT_BA/dt.
% The first three exact parameterizations use a central difference. Small-angle
% and transformation-matrix derivatives are analytic.
    if nargin<3, error('Specify method, state, and rates.'); end
    if nargin<4 || isempty(h), h=1e-6; end
    validateattributes(h,{'numeric'},{'real','finite','scalar','positive'},mfilename,'h');
    key=localMethodKey(method); isApproximate=true; derivativeMethod='central difference';
    switch key
        case 'euler'
            validateattributes(state,{'numeric'},{'real','finite','vector','numel',3}); state=state(:);
            validateattributes(rates,{'numeric'},{'real','finite','vector','numel',3}); rates=rates(:);
            Rp=RotationTensorFactory('Euler',state+h*rates); Rm=RotationTensorFactory('Euler',state-h*rates);
            dR_dt=(Rp-Rm)/(2*h); name='Euler';
        case 'axisangle'
            localRequireFields(state,{'n','gamma'},'state'); localRequireFields(rates,{'nDot','gammaDot'},'rates');
            n=localVector(state.n,3,'state.n');
            if abs(norm(n)-1)>1e-10, error('Axis n must be unit length.'); end
            gamma=localScalar(state.gamma,'state.gamma'); nDot=localVector(rates.nDot,3,'rates.nDot');
            gammaDot=localScalar(rates.gammaDot,'rates.gammaDot');
            if abs(n.'*nDot)>1e-8*max(1,norm(nDot)), error('For a unit axis, n''*nDot must be zero.'); end
            np=n+h*nDot; np=np/norm(np); nm=n-h*nDot; nm=nm/norm(nm);
            Rp=RotationTensorFactory('AxisAngle',np,gamma+h*gammaDot);
            Rm=RotationTensorFactory('AxisAngle',nm,gamma-h*gammaDot);
            dR_dt=(Rp-Rm)/(2*h); name='AxisAngle';
        case 'quaternion'
            q=localVector(state,4,'quaternion'); qDot=localVector(rates,4,'quaternion rate');
            if abs(norm(q)-1)>1e-10, error('Quaternion q must have unit norm.'); end
            if abs(q.'*qDot)>1e-8*max(1,norm(qDot)), error('For a unit quaternion, q''*qDot must be zero.'); end
            qp=q+h*qDot; qp=qp/norm(qp); qm=q-h*qDot; qm=qm/norm(qm);
            Rp=RotationTensorFactory('Quaternion',qp); Rm=RotationTensorFactory('Quaternion',qm);
            dR_dt=(Rp-Rm)/(2*h); name='Quaternion';
        case 'smallangles'
            localVector(state,3,'small-angle state');
            deltaDot=localVector(rates,3,'small-angle rate'); p=deltaDot(1); q=deltaDot(2); r=deltaDot(3);
            dR_dt=[0 -r q; r 0 -p; -q p 0]; name='SmallAngles'; isApproximate=true; derivativeMethod='analytic';
        case 'transformationmatrix'
            validateattributes(state,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T_BA');
            validateattributes(rates,{'numeric'},{'real','finite','size',[3 3]},mfilename,'dT_BA_dt');
            T=state; dT=rates;
            if norm(T.'*T-eye(3),'fro')>1e-8 || abs(det(T)-1)>1e-8, error('T_BA must be a proper orthogonal matrix.'); end
            tangentErr=norm(dT*T.'+T*dT.','fro');
            if tangentErr>1e-7*max(1,norm(dT,'fro')), error('dT_BA_dt violates the orthogonal-matrix tangent condition.'); end
            dR_dt=dT.'; name='TransformationMatrix'; isApproximate=false; derivativeMethod='analytic';
        otherwise
            error('Unsupported rotation input method.');
    end
    validateattributes(dR_dt,{'numeric'},{'real','finite','size',[3 3]},mfilename,'dR_dt');
    if nargout>1
        info=struct('method',name,'isApproximate',isApproximate,'derivativeMethod',derivativeMethod,'stepSize',h);
    end
end

function key=localMethodKey(method)
    if isstring(method)&&isscalar(method), method=char(method); end
    if ~ischar(method), error('Method must be a char vector or scalar string.'); end
    key=lower(regexprep(strtrim(method),'[^a-zA-Z]',''));
    switch key
        case {'euler','eulerangles'}, key='euler';
        case 'axisangle', key='axisangle';
        case {'quaternion','quat'}, key='quaternion';
        case {'smallangles','smallangle'}, key='smallangles';
        case {'transformationmatrix','transformation','dcm'}, key='transformationmatrix';
        otherwise, error('Unknown method "%s".',method);
    end
end
function localRequireFields(s,fields,label)
    if ~isstruct(s)||~isscalar(s), error('%s must be a scalar struct.',label); end
    for k=1:numel(fields), if ~isfield(s,fields{k}), error('%s must contain field %s.',label,fields{k}); end, end
end
function v=localVector(v,n,label)
    validateattributes(v,{'numeric'},{'real','finite','vector','numel',n},mfilename,label); v=v(:);
end
function x=localScalar(x,label)
    validateattributes(x,{'numeric'},{'real','finite','scalar'},mfilename,label);
end
