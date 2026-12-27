function testAttitudeModule
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'pack'));c=tic;
for w={[0 0 0],[30 0 0],[0 0 30],[10 5 15]}
 s=simulateAttitude([0 0 0],w{1},[0 0 0],4,.05,1e-10,1e-12);assert(max(s.err(:,1))<1e-5);v=s.err(:,2);assert(max(v(isfinite(v)))<1e-5);assert(max(s.orth)<1e-7);assert(max(s.qnorm)<1e-7);
end
s=simulateAttitude([0 0 0],[0 30 0],[0 0 0],4,.05,1e-10,1e-12);expected=acos(1e-3)/deg2rad(30);assert(isfinite(s.stop)&&abs(s.stop-expected)<1e-6,'Euler stop time incorrect');assert(all(isnan(s.err(s.t>=s.stop,2))),'Euler error must be NaN after stop');assert(all(isfinite(s.err(s.t<s.stop,2))),'Missing pre-stop Euler samples');assert(all(isfinite(s.err(:,1))),'DCM/Q must continue');
s=simulateAttitude([0 0 0],[0 0 30],[0 0 0],3,.05,1e-10,1e-12);assert(norm(s.R(:,:,end)-[0 -1 0;1 0 0;0 0 1],'fro')<1e-7);
s=simulateAttitude([0 0 0],[0 0 0],[1 2 3],10,.05,1e-10,1e-12);assert(max(s.err(:,1))<1e-5);
fprintf('Attitude module tests passed in %.4f s\n',toc(c));
end
