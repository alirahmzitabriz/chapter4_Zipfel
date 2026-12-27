function qUnit = quaternionNormalization(q)
%QUATERNIONNORMALIZATION Normalize a scalar-first rotation quaternion.
    validateattributes(q,{'numeric'},{'real','finite','vector','numel',4},mfilename,'q'); q=q(:);
    nq=norm(q);
    if nq<1e-12, error('Cannot normalize a zero quaternion.'); end
    qUnit=q/nq;
end
