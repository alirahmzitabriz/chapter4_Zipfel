function T_corrected = dcmOrthogonalityCorrection(T, iterations)
%DCMORTHOGONALITYCORRECTION Zipfel's one-step DCM orthogonality correction.
%   Eq. (p.134): T_new = T + 0.5*(I - T*T.')*T.
%   Repetition can be requested with the optional positive integer iterations.
    if nargin<2 || isempty(iterations), iterations=1; end
    validateattributes(T,{'numeric'},{'real','finite','size',[3 3]},mfilename,'T');
    validateattributes(iterations,{'numeric'},{'real','finite','scalar','integer','>=',1},mfilename,'iterations');
    if det(T)<=0, error('T must have positive determinant; this correction is intended for a near-rotation DCM.'); end
    T_corrected=T;
    for k=1:iterations
        T_corrected=T_corrected+0.5*(eye(3)-T_corrected*T_corrected.')*T_corrected;
    end
    if det(T_corrected)<=0, error('Correction did not preserve a proper rotation.'); end
end
