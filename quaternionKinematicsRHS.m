function qDot = quaternionKinematicsRHS(q, bodyRates, correctionGain)
%QUATERNIONKINEMATICSRHS Zipfel Eq. (4.77), scalar-first quaternion rates.
%   q=[q0;q1;q2;q3], bodyRates=[p;q;r] in rad/s.
%   Optional correctionGain adds k*(1-q'*q)*q to limit norm drift.
    if nargin<2, error('Specify quaternion q and bodyRates [p;q;r].'); end
    if nargin<3 || isempty(correctionGain), correctionGain=0; end
    validateattributes(q,{'numeric'},{'real','finite','vector','numel',4},mfilename,'q'); q=q(:);
    validateattributes(bodyRates,{'numeric'},{'real','finite','vector','numel',3},mfilename,'bodyRates'); bodyRates=bodyRates(:);
    validateattributes(correctionGain,{'numeric'},{'real','finite','scalar','nonnegative'},mfilename,'correctionGain');
    if norm(q)<1e-12, error('Quaternion q must be nonzero.'); end
    p=bodyRates(1); r2=bodyRates(2); r3=bodyRates(3);
    G=[0 -p -r2 -r3; p 0 r3 -r2; r2 -r3 0 p; r3 r2 -p 0];
    qDot=0.5*G*q + correctionGain*(1-q.'*q)*q;
end
