function setF4Attitude(F4,T_BA,positionA)
% Passive T_BA maps reference A components into body B. Display uses T_BA'.
% Position is in reference A axes and original mesh units (not assumed SI).
if nargin<3, positionA=zeros(3,1); end
validateattributes(positionA,{'numeric'},{'real','finite','vector','numel',3});
validateattributes(T_BA,{'numeric'},{'real','finite','size',[3 3]});
if norm(T_BA.'*T_BA-eye(3),'fro')>1e-8 || abs(det(T_BA)-1)>1e-8
    error('T_BA must be a proper rotation.');
end
if ~isstruct(F4)||~isfield(F4,'Transform')||~isgraphics(F4.Transform,'hgtransform')
    error('Invalid aircraft graphics handle.');
end
F4.Transform.Matrix=[T_BA.' positionA(:);0 0 0 1];
% Fixed reference axes, not body axes, after applying attitude.
xlabel(F4.Axes,'X_A'); ylabel(F4.Axes,'Y_A'); zlabel(F4.Axes,'Z_A');
title(F4.Axes,'Aircraft attitude in reference coordinates A');
% Fit all rotated vertices, including translated geometry.
v=F4.VerticesBody*T_BA+positionA(:).';
r=max(max(v,[],1)-min(v,[],1)); margin=max(0.15*r,eps);
lo=min(v,[],1)-margin; hi=max(v,[],1)+margin;
xlim(F4.Axes,[lo(1) hi(1)]); ylim(F4.Axes,[lo(2) hi(2)]); zlim(F4.Axes,[lo(3) hi(3)]);
end
