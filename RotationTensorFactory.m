function [R, info] = RotationTensorFactory(method, varargin)
%ROTATIONTENSORFACTORY Create R using one of five explicit representations.
%   Euler:                  [yaw;pitch;roll] or yaw,pitch,roll (rad)
%   AxisAngle:              n,gamma (n unit, gamma rad)
%   Quaternion:             q=[q0;q1;q2;q3] (scalar first, unit)
%   SmallAngles:            delta=[dphi;dtheta;dpsi] (rad; first-order)
%   TransformationMatrix:   T_BA (proper orthogonal), returns R_BA=T_BA.'
    if nargin < 1, error('RotationTensorFactory:MissingMethod','Specify an input method.'); end
    key = localMethodKey(method);
    switch key
        case 'euler'
            if numel(varargin)==1
                a=varargin{1}; validateattributes(a,{'numeric'},{'real','finite','vector','numel',3}); a=a(:);
                yaw=a(1); pitch=a(2); roll=a(3);
            elseif numel(varargin)==3
                yaw=varargin{1}; pitch=varargin{2}; roll=varargin{3};
            else
                error('RotationTensorFactory:EulerInputs','Use [yaw;pitch;roll] or yaw,pitch,roll.');
            end
            R=rotationTensorFromEulerAngles(yaw,pitch,roll); name='Euler'; approximate=false;
        case 'axisangle'
            if numel(varargin)~=2, error('RotationTensorFactory:AxisAngleInputs','Use n,gamma.'); end
            R=rotationTensorFromAxisAngle(varargin{1},varargin{2}); name='AxisAngle'; approximate=false;
        case 'quaternion'
            if numel(varargin)~=1, error('RotationTensorFactory:QuaternionInputs','Use q=[q0;q1;q2;q3].'); end
            R=rotationTensorFromQuaternion(varargin{1}); name='Quaternion'; approximate=false;
        case 'smallangles'
            if numel(varargin)~=1, error('RotationTensorFactory:SmallAngleInputs','Use delta=[dphi;dtheta;dpsi].'); end
            [R,~,~]=rotationTensorFromSmallAngles(varargin{1}); name='SmallAngles'; approximate=true;
        case 'transformationmatrix'
            if numel(varargin)~=1, error('RotationTensorFactory:TMInputs','Use T_BA.'); end
            R=rotationTensorFromTransformationMatrix(varargin{1}); name='TransformationMatrix'; approximate=false;
        otherwise
            error('RotationTensorFactory:UnknownMethod','Unsupported method.');
    end
    validateattributes(R,{'numeric'},{'real','finite','size',[3 3]},mfilename,'R');
    orthErr=norm(R.'*R-eye(3),'fro'); detR=det(R); tol=1e-8;
    if ~approximate && (orthErr>tol || abs(detR-1)>tol)
        error('RotationTensorFactory:InvalidRotation','Selected method did not produce a proper rotation tensor.');
    end
    if nargout>1
        info=struct('method',name,'isApproximate',approximate, ...
            'orthogonalityError',orthErr,'determinant',detR, ...
            'isProperOrthogonal',orthErr<=tol && abs(detR-1)<=tol);
    end
end

function key=localMethodKey(method)
    if isstring(method) && isscalar(method), method=char(method); end
    if ~ischar(method), error('Method must be a char vector or scalar string.'); end
    key=lower(regexprep(strtrim(method),'[^a-zA-Z]',''));
    switch key
        case {'euler','eulerangles'}, key='euler';
        case {'axisangle'}, key='axisangle';
        case {'quaternion','quat'}, key='quaternion';
        case {'smallangles','smallangle'}, key='smallangles';
        case {'transformationmatrix','transformation','dcm'}, key='transformationmatrix';
        otherwise, error('Unknown rotation input method "%s".',method);
    end
end
