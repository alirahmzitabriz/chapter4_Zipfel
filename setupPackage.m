function setupPackage()
%SETUPPACKAGE Add this package to the MATLAB path and check Chapter 3 dependency.
    packageRoot=fileparts(mfilename('fullpath'));
    addpath(genpath(packageRoot));
    fprintf('Aerospace Kinematics Chapter 4 package added to MATLAB path.\n');
    if exist('EulerTM','file')~=2
        warning(['EulerTM.m was not found. Add your original Chapter 3 folder ', ...
                 '(containing EulerTM.m and TM_BG.m) to the MATLAB path to enable Euler-angle rotation-tensor generation.']);
    else
        fprintf('EulerTM.m found: %s\n',which('EulerTM'));
    end
    fprintf('Run runAllTests to execute the package tests.\n');
end
