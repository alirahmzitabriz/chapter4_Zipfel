function results = runAllTests()
root=fileparts(mfilename('fullpath')); addpath(root);
t=tic; results=runComprehensiveTests();
try
    testPhysicalKinematics(); ok=true; msg='Passed';
catch ME
    ok=false; msg=ME.message;
end
results.groupNames{end+1}='Independent physical kinematics';
results.groupPassed(end+1)=ok; results.groupMessages{end+1}=msg;
results.totalGroups=numel(results.groupPassed);
results.passedGroups=sum(results.groupPassed);
results.failedGroups=sum(~results.groupPassed);
results.success=all(results.groupPassed)&&results.manualFunctionsPresent;
results.elapsedSeconds=toc(t);
fprintf('Final: %d/%d groups passed in %.3f s\n',results.passedGroups,results.totalGroups,results.elapsedSeconds);
end
