function F4=demoF4Attitude()
% Standalone graphics smoke test; requires MATLAB R2018b or later.
F4=loadF4Model(); a=pi/6;
T=[cos(a) sin(a) 0;-sin(a) cos(a) 0;0 0 1];
setF4Attitude(F4,T);
assert(norm(F4.Transform.Matrix(1:3,1:3)-T.','fro')<1e-12);
view(F4.Axes,3); drawnow;
end
