function testAnalyticReference
% Independent closed-form reference; no package rotation constructors.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'pack')); timer=tic;
for axis=1:3
 w=zeros(3,1);w(axis)=30;
 s=simulateAttitude([0 0 0],w,[0 0 0],6,.05,1e-10,1e-12);
 for k=1:numel(s.t)
  a=pi*s.t(k)/6; c=cos(a); b=sin(a);
  switch axis
   case 1,R=[1 0 0;0 c -b;0 b c];
   case 2,R=[c 0 b;0 1 0;-b 0 c];
   case 3,R=[c -b 0;b c 0;0 0 1];
  end
  assert(norm(s.R(:,:,k)-R,'fro')<1e-7,'Quaternion analytic reference');
  assert(norm(reshape(s.rawDCM(k,:),3,3)-R,'fro')<1e-7,'Raw DCM analytic reference');
 end
end
s=simulateAttitude([0 0 0],[0 0 0],[0 0 3],10,.05,1e-10,1e-12);
a=pi*150/180; R=[cos(a) -sin(a) 0;sin(a) cos(a) 0;0 0 1];
assert(norm(s.R(:,:,end)-R,'fro')<1e-7);
fprintf('Analytic reference tests passed in %.4f s\n',toc(timer));
end
