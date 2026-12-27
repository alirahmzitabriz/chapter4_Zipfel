function testRotationModule
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'pack')); t=tic;
angles=[0 0 0;30 15 20;180 0 0;0 90 45;30 -90 70;179.999 0 0];
for i=1:size(angles,1)
 a=deg2rad(angles(i,:)); T=TM_BG(a(1),a(2),a(3)); s=rotationRepresentations(T);
 assert(norm(rotationTensorFromQuaternion(s.q)-T','fro')<1e-8);
 assert(norm(rotationTensorFromAxisAngle(s.axis,s.angle)-T','fro')<1e-8);
 e=s.euler; assert(norm(TM_BG(e(1),e(2),e(3))-T,'fro')<1e-8);
end
rejected=false; try, rotationRepresentations(diag([1 1 -1])); catch, rejected=true; end; assert(rejected);
fprintf('Rotation module tests passed in %.4f s\n',toc(t));
end
