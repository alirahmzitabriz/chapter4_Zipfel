function report=verifyChapter4(includeGUI)
% Run from package root. Optional desktop GUI checks.
if nargin==0,includeGUI=true;end
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'pack'),fullfile(root,'Aircraft_Model'));
names={'Core package','Rotation tensor','Kinematics','Attitude','Analytic reference'};
checks={@core,@testRotationModule,@testKinematicsModule,@testAttitudeModule,@testAnalyticReference};
if includeGUI,names{end+1}='GUI smoke';checks{end+1}=@testGUISmoke;end
clock=tic; report=struct('name',names,'passed',false,'seconds',NaN,'message','');
for k=1:numel(checks)
 t=tic;try,checks{k}();report(k).passed=true;report(k).message='PASS';catch ME,report(k).message=ME.message;end
 report(k).seconds=toc(t);fprintf('%s: %s (%.4f s)\n',names{k},report(k).message,report(k).seconds);
end
fprintf('Chapter 4: %d/%d passed; total %.4f s\n',sum([report.passed]),numel(report),toc(clock));
if ~all([report.passed]),warning('Chapter4:VerificationFailed','One or more checks failed.');end
end
function core
r=runAllTests();assert(r.success,'Core package tests failed');
end
