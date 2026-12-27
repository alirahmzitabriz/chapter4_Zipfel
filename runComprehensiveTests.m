function results = runComprehensiveTests()
%RUNCOMPREHENSIVETESTS Comprehensive verification suite for the supplied
% Zipfel Chapter 3 and Chapter 4 MATLAB functions.
%
% HOW TO RUN
%   1) Extract the ZIP file.
%   2) Set MATLAB Current Folder to the extracted folder, or add it to path.
%   3) Run:  results = runComprehensiveTests;
%
% The suite checks all non-interactive functions in the supplied package.
% RotationTensorInput and AngularVelocityInput are interactive menu functions
% and are therefore listed as manual checks at the end.
%
% All angles are in radians. Quaternion order is scalar-first [q0;q1;q2;q3].

root = fileparts(mfilename('fullpath'));
addpath(genpath(root));

fprintf('\n============================================================\n');
fprintf(' ZIPFEL CHAPTER 3 + CHAPTER 4: COMPREHENSIVE TEST SUITE\n');
fprintf('============================================================\n');
fprintf('Test folder: %s\n\n', root);

groupNames = { ...
    'Chapter 3 - elementary transformation matrices', ...
    'Chapter 3 - matrix, vector, Euler-angle utility functions', ...
    'Chapter 3 - complete coordinate-frame graph', ...
    'Chapter 4 - rotation constructors and factory', ...
    'Chapter 4 - rotation-tensor derivative factory', ...
    'Chapter 4 - rotational derivatives and linear motion', ...
    'Chapter 4 - angular velocity and Euler transformation', ...
    'Chapter 4 - Euler, quaternion and DCM kinematics', ...
    'Integration - existing Chapter 3/4 test suites and demo'};

groupFunctions = {@testChapter3ElementaryMatrices, ...
    @testChapter3UtilityFunctions, ...
    @testChapter3FrameGraph, ...
    @testChapter4RotationConstructors, ...
    @testChapter4DerivativeFactory, ...
    @testChapter4RotationalAndLinearDerivatives, ...
    @testChapter4AngularVelocity, ...
    @testChapter4AttitudeKinematics, ...
    @testIntegrationAndExistingSuites};

passed = false(size(groupNames));
messages = cell(size(groupNames));

for k = 1:numel(groupNames)
    fprintf('\n[%d/%d] %s\n', k, numel(groupNames), groupNames{k});
    try
        groupFunctions{k}();
        passed(k) = true;
        messages{k} = 'Passed';
        fprintf('  [PASS] %s\n', groupNames{k});
    catch ME
        passed(k) = false;
        messages{k} = sprintf('%s: %s', ME.identifier, ME.message);
        fprintf(2, '  [FAIL] %s\n', groupNames{k});
        fprintf(2, '         %s\n', ME.message);
    end
end

manualFunctions = {'RotationTensorInput','AngularVelocityInput'};
manualAvailable = false(size(manualFunctions));
for k = 1:numel(manualFunctions)
    manualAvailable(k) = exist(manualFunctions{k}, 'file') == 2;
end

results = struct();
results.totalGroups = numel(groupNames);
results.passedGroups = sum(passed);
results.failedGroups = sum(~passed);
results.groupNames = groupNames;
results.groupPassed = passed;
results.groupMessages = messages;
results.manualFunctions = manualFunctions;
results.manualFunctionsAvailable = manualAvailable;
results.manualFunctionsPresent = all(manualAvailable);
results.success = all(passed) && results.manualFunctionsPresent;

fprintf('\n============================================================\n');
fprintf('SUMMARY: %d/%d groups passed; %d group(s) failed.\n', ...
    results.passedGroups, results.totalGroups, results.failedGroups);
if results.success
    fprintf('All automated Chapter 3/4 test groups passed.\n');
else
    fprintf(2, 'One or more test groups failed. Review the [FAIL] messages above.\n');
end
fprintf('\nMANUAL INTERACTIVE CHECKS\n');
for k = 1:numel(manualFunctions)
    if manualAvailable(k)
        fprintf('  [MANUAL] %s is present. Run it in the Command Window and follow its prompts.\n', ...
            manualFunctions{k});
    else
        fprintf('  [MISSING] %s was not found on the MATLAB path.\n', manualFunctions{k});
    end
end
fprintf('\nSuggested manual commands:\n');
fprintf('  RotationTensorInput\n');
fprintf('  AngularVelocityInput\n');
fprintf('============================================================\n\n');
end

%% CHAPTER 3: ELEMENTARY TRANSFORMATION MATRICES
function testChapter3ElementaryMatrices()
p = sampleParameters();

names = {'TM_IH','TM_EI','TM_GE','TM_BG','TM_BS','TM_SB','TM_WS', ...
    'TM_WB','TM_BR','TM_RB','TM_RA','TM_AR','TM_AB','TM_VG', ...
    'TM_LE','TM_BL','TM_VL','TM_LG'};

matrices = {TM_IH(p.epsilon), TM_EI(p.xi), TM_GE(p.longitude,p.latitude), ...
    TM_BG(p.yaw,p.pitch,p.roll), TM_BS(p.alpha), TM_SB(p.alpha), ...
    TM_WS(p.beta), TM_WB(p.alpha,p.beta), TM_BR(p.aero_roll), ...
    TM_RB(p.aero_roll), TM_RA(p.alpha_total), TM_AR(p.alpha_total), ...
    TM_AB(p.alpha_total,p.aero_roll), TM_VG(p.heading,p.flight_path), ...
    TM_LE(p.longitude0,p.latitude0), TM_BL(p.yaw,p.pitch,p.roll), ...
    TM_VL(p.heading,p.flight_path), ...
    TM_LG(p.longitude0,p.latitude0,p.longitude,p.latitude)};

for k = 1:numel(matrices)
    assertProperRotation(matrices{k}, 2e-10, names{k});
end

% Inverse transformations must be transposes.
assertNear(TM_AR(p.alpha_total), TM_RA(p.alpha_total).', 1e-12, 'TM_AR inverse relation');
assertNear(TM_RB(p.aero_roll), TM_BR(p.aero_roll).', 1e-12, 'TM_RB inverse relation');
assertNear(TM_SB(p.alpha), TM_BS(p.alpha).', 1e-12, 'TM_SB inverse relation');

% Composite Chapter 3 transformations.
assertNear(TM_WB(p.alpha,p.beta), ...
    TM_WS(p.beta)*TM_SB(p.alpha), 1e-12, 'TM_WB composition');
assertNear(TM_AB(p.alpha_total,p.aero_roll), ...
    TM_AR(p.alpha_total)*TM_RB(p.aero_roll), 1e-12, 'TM_AB composition');
assertNear(TM_LG(p.longitude0,p.latitude0,p.longitude,p.latitude), ...
    TM_LE(p.longitude0,p.latitude0)*TM_GE(p.longitude,p.latitude).', ...
    1e-12, 'TM_LG composition');

% Aliased local-level and geographic transformations.
assertNear(TM_BL(p.yaw,p.pitch,p.roll), TM_BG(p.yaw,p.pitch,p.roll), ...
    1e-12, 'TM_BL/TM_BG convention');
assertNear(TM_VL(p.heading,p.flight_path), TM_VG(p.heading,p.flight_path), ...
    1e-12, 'TM_VL/TM_VG convention');
assertNear(TM_LE(p.longitude0,p.latitude0), ...
    TM_GE(p.longitude0,p.latitude0), 1e-12, 'TM_LE/TM_GE anchor relation');

% Coincident local-level and geographic locations must have identical axes.
assertNear(TM_LG(p.longitude0,p.latitude0,p.longitude0,p.latitude0), ...
    eye(3), 1e-12, 'TM_LG at the anchor location');

% Zero-angle checks for elementary rotations.
assertNear(TM_IH(0), eye(3), 1e-12, 'TM_IH zero angle');
assertNear(TM_EI(0), eye(3), 1e-12, 'TM_EI zero angle');
assertNear(TM_BG(0,0,0), eye(3), 1e-12, 'TM_BG zero angles');
assertNear(TM_BS(0), eye(3), 1e-12, 'TM_BS zero angle');
assertNear(TM_BR(0), eye(3), 1e-12, 'TM_BR zero angle');
assertNear(TM_RA(0), eye(3), 1e-12, 'TM_RA zero angle');
assertNear(TM_WS(0), eye(3), 1e-12, 'TM_WS zero angle');
assertNear(TM_VG(0,0), eye(3), 1e-12, 'TM_VG zero angles');

% The two user-facing Chapter 3 Euler helpers must agree with TM_BG.
assertNear(EulerTM(p.yaw,p.pitch,p.roll), TM_BG(p.yaw,p.pitch,p.roll), ...
    1e-12, 'EulerTM wrapper');
angles = EulerAnglesFromTM(TM_BG(p.yaw,p.pitch,p.roll));
assertNear(wrapAngle(angles-[p.yaw;p.pitch;p.roll]), zeros(3,1), ...
    1e-10, 'EulerAnglesFromTM round trip');
end

%% CHAPTER 3: GENERAL UTILITIES
function testChapter3UtilityFunctions()
p = sampleParameters();

% CheckRotationMatrix: proper, improper, and non-finite matrices.
[ok, metrics] = CheckRotationMatrix(TM_BG(p.yaw,p.pitch,p.roll), 1e-10);
assert(ok && metrics.finite && metrics.determinant > 0.999999999, ...
    'CheckRotationMatrix rejected a proper rotation.');
[okBad, metricsBad] = CheckRotationMatrix(diag([1 1 -1]), 1e-10);
assert(~okBad && metricsBad.determinant < 0, ...
    'CheckRotationMatrix did not reject a reflection.');
[okNan, metricsNan] = CheckRotationMatrix([NaN 0 0;0 1 0;0 0 1]);
assert(~okNan && ~metricsNan.finite, ...
    'CheckRotationMatrix did not flag a non-finite matrix.');

% ComposeFrameMatrices uses left-to-right matrix multiplication.
A = TM_IH(p.epsilon); B = TM_EI(p.xi); C = TM_GE(p.longitude,p.latitude);
assertNear(ComposeFrameMatrices(C,B,A), C*B*A, 1e-12, ...
    'ComposeFrameMatrices three-frame order');
assertNear(ComposeFrameMatrices(A), A, 1e-12, ...
    'ComposeFrameMatrices one-matrix case');
assertThrows(@() ComposeFrameMatrices(), 'ComposeFrameMatrices no-input validation');

% TransformVector: column/row orientation, inverse mapping, and norm.
T = TM_BG(p.yaw,p.pitch,p.roll);
v = [12.4;-3.1;0.8];
vB = TransformVector(T,v);
assertNear(vB,T*v,1e-12,'TransformVector column input');
assertNear(TransformVector(T.',vB),v,1e-12,'TransformVector inverse');
assertNear(norm(vB),norm(v),1e-12,'TransformVector norm preservation');
vRow = TransformVector(T,v.');
assert(isrow(vRow),'TransformVector did not preserve row-vector orientation.');
assertNear(vRow,(T*v).',1e-12,'TransformVector row input');

% Euler-angle extraction: reconstruction and singularity/error handling.
Tbg = TM_BG(p.yaw,p.pitch,p.roll);
eul = EulerAnglesFromTM(Tbg);
assertNear(wrapAngle(eul-[p.yaw;p.pitch;p.roll]),zeros(3,1),1e-10, ...
    'EulerAnglesFromTM extraction');
assertThrows(@() EulerAnglesFromTM(eye(3)*2), ...
    'EulerAnglesFromTM rejects a non-rotation matrix');
assertThrows(@() EulerAnglesFromTM(TM_BG(0,pi/2,0)), ...
    'EulerAnglesFromTM gimbal-lock guard');

% RequiredTransformAngles: representative routes and validation.
assert(isequal(RequiredTransformAngles('B','W','G'),{'alpha','beta'}), ...
    'RequiredTransformAngles B-to-W fields are incorrect.');
assert(isequal(RequiredTransformAngles('H','B','G'), ...
    {'epsilon','xi','longitude','latitude','yaw','pitch','roll'}), ...
    'RequiredTransformAngles H-to-B fields are incorrect.');
assert(isequal(RequiredTransformAngles('G','B','L'), ...
    {'longitude','latitude','longitude0','latitude0','yaw','pitch','roll'}), ...
    'RequiredTransformAngles G-to-B with L reference is incorrect.');
assertThrows(@() RequiredTransformAngles('X','B','G'), ...
    'RequiredTransformAngles unknown-frame guard');
assertThrows(@() RequiredTransformAngles('B','W','X'), ...
    'RequiredTransformAngles invalid-reference guard');
end

%% CHAPTER 3: COMPLETE FRAME GRAPH
function testChapter3FrameGraph()
p = sampleParameters();
frames = {'H','I','E','G','L','B','S','W','R','A','V'};
refs = {'G','L'};

% Every frame must connect to every other frame in both reference branches.
% This checks all 11 x 11 ordered source/target pairs for each branch.
for ir = 1:numel(refs)
    ref = refs{ir};
    for is = 1:numel(frames)
        for it = 1:numel(frames)
            source = frames{is}; target = frames{it};
            T = CoordinateTransform(source,target,p,ref);
            Tback = CoordinateTransform(target,source,p,ref);
            assertProperRotation(T,2e-9, ...
                sprintf('CoordinateTransform %s->%s (reference %s)',source,target,ref));
            assertNear(Tback*T,eye(3),3e-9, ...
                sprintf('CoordinateTransform inverse %s<->%s (reference %s)',source,target,ref));
            if strcmp(source,target)
                assertNear(T,eye(3),1e-12,'CoordinateTransform same-frame identity');
            end
        end
    end
end

% Validate important routes and their expected explicit compositions.
[T_BH, routeBH] = CoordinateTransform('H','B',p,'G');
expectedBH = TM_BG(p.yaw,p.pitch,p.roll)*TM_GE(p.longitude,p.latitude)* ...
    TM_EI(p.xi)*TM_IH(p.epsilon);
assertNear(T_BH,expectedBH,1e-12,'CoordinateTransform H-to-B composition');
assert(isequal(routeBH,{'H','I','E','G','B'}), ...
    'CoordinateTransform returned an unexpected H-to-B route.');

[T_WB,routeWB] = CoordinateTransform('B','W',p,'G');
assertNear(T_WB,TM_WB(p.alpha,p.beta),1e-12,'CoordinateTransform B-to-W');
assert(isequal(routeWB,{'B','S','W'}), ...
    'CoordinateTransform B-to-W route must include S.');

[T_AB,routeAB] = CoordinateTransform('B','A',p,'G');
assertNear(T_AB,TM_AB(p.alpha_total,p.aero_roll),1e-12, ...
    'CoordinateTransform B-to-A');
assert(isequal(routeAB,{'B','R','A'}), ...
    'CoordinateTransform B-to-A route must include R.');

% Local-level branch must use its fixed anchor.
T_GB_L = CoordinateTransform('G','B',p,'L');
expected_GB_L = TM_BL(p.yaw,p.pitch,p.roll)*TM_LE(p.longitude0,p.latitude0)* ...
    TM_GE(p.longitude,p.latitude).';
assertNear(T_GB_L,expected_GB_L,1e-12, ...
    'CoordinateTransform G-to-B through fixed local-level axes');

% Default-argument and error handling paths.
assertNear(CoordinateTransform('G','B'),TM_BG(0,0,0),1e-12, ...
    'CoordinateTransform default parameters');
assertThrows(@() CoordinateTransform('E','L',struct(),'G'), ...
    'CoordinateTransform requires local-level anchor');
assertThrows(@() CoordinateTransform('X','B',p,'G'), ...
    'CoordinateTransform unknown frame');
assertThrows(@() CoordinateTransform('B','W',p,'X'), ...
    'CoordinateTransform invalid reference system');
end

%% CHAPTER 4: ROTATION CONSTRUCTORS AND FACTORY
function testChapter4RotationConstructors()
p = sampleParameters();
tol = 2e-10;

% Axis-angle and scalar-first quaternion must represent the same +90 deg yaw.
Raxis = rotationTensorFromAxisAngle([0;0;1],pi/2);
qz = [cos(pi/4);0;0;sin(pi/4)];
Rq = rotationTensorFromQuaternion(qz);
Rexpected = [0 -1 0;1 0 0;0 0 1];
assertNear(Raxis,Rexpected,tol,'Axis-angle positive z rotation');
assertNear(Rq,Rexpected,tol,'Quaternion positive z rotation');
assertNear(rotationTensorFromQuaternion(-qz),Rq,tol, ...
    'Quaternion q and -q equivalence');
assertProperRotation(Raxis,tol,'Axis-angle constructor');
assertProperRotation(Rq,tol,'Quaternion constructor');

% Euler constructor must match the transpose of the Chapter 3 coordinate TM.
Reuler = rotationTensorFromEulerAngles(p.yaw,p.pitch,p.roll);
assertNear(Reuler,TM_BG(p.yaw,p.pitch,p.roll).',tol, ...
    'Euler rotation tensor convention');

% First-order small-angle expression and returned error quantities.
delta = [2e-5;-3e-5;4e-5];
[Rs,epsilonR,epsilonr] = rotationTensorFromSmallAngles(delta);
K = [0 -delta(3) delta(2); delta(3) 0 -delta(1); -delta(2) delta(1) 0];
assertNear(epsilonR,K,tol,'Small-angle skew matrix');
assertNear(epsilonr,delta,tol,'Small-angle vector return');
assertNear(Rs,eye(3)+K,tol,'Small-angle first-order matrix');
assert(norm(Rs.'*Rs-eye(3),'fro')>0, ...
    'Small-angle test input should demonstrate that the approximation is not exactly orthogonal.');

% Transformation-matrix constructor returns T transpose after validating T.
T = TM_BG(p.yaw,p.pitch,p.roll);
assertNear(rotationTensorFromTransformationMatrix(T),T.',tol, ...
    'Transformation-matrix constructor');

% RotationTensorFactory: every supported branch and info structure.
[R1,i1] = RotationTensorFactory('Euler',[p.yaw;p.pitch;p.roll]);
assertNear(R1,Reuler,tol,'RotationTensorFactory Euler');
assert(strcmp(i1.method,'Euler') && ~i1.isApproximate && i1.isProperOrthogonal, ...
    'Euler factory info is incorrect.');
assertNear(RotationTensorFactory('Euler angles',p.yaw,p.pitch,p.roll),Reuler,tol, ...
    'Euler factory alias and scalar inputs');
assertNear(RotationTensorFactory('AxisAngle',[0;0;1],pi/2),Raxis,tol, ...
    'RotationTensorFactory axis-angle');
assertNear(RotationTensorFactory('quat',qz),Rq,tol, ...
    'RotationTensorFactory quaternion alias');
[RsFactory,isSmall] = RotationTensorFactory('small-angle',delta);
assertNear(RsFactory,Rs,tol,'RotationTensorFactory small-angle');
assert(isSmall.isApproximate, ...
    'Small-angle factory info must mark the result approximate.');
assertNear(RotationTensorFactory('DCM',T),T.',tol, ...
    'RotationTensorFactory transformation matrix alias');

% Invalid-input guards for all constructor families.
assertThrows(@() rotationTensorFromAxisAngle([0;0;2],0.2), ...
    'Axis-angle rejects a non-unit axis');
assertThrows(@() rotationTensorFromQuaternion([2;0;0;0]), ...
    'Quaternion constructor rejects a non-unit quaternion');
assertThrows(@() rotationTensorFromTransformationMatrix(2*eye(3)), ...
    'Transformation-matrix constructor rejects a non-rotation');
assertThrows(@() RotationTensorFactory('not-a-method',eye(3)), ...
    'RotationTensorFactory rejects an unknown method');
end

%% CHAPTER 4: ROTATION-TENSOR DERIVATIVE FACTORY
function testChapter4DerivativeFactory()
tol = 3e-6;
h = 1e-6;
w = 0.7;
Kz = [0 -1 0;1 0 0;0 0 0];

% Euler-angle central-difference derivative (numerical approximation).
eul = [0.4;-0.2;0.3]; eulRate = [0.2;-0.1;0.15];
[dRe,infoE] = RotationTensorDerivativeFactory('Euler',eul,eulRate,h);
Rep = rotationTensorFromEulerAngles(eul(1)+h*eulRate(1), ...
    eul(2)+h*eulRate(2),eul(3)+h*eulRate(3));
Rem = rotationTensorFromEulerAngles(eul(1)-h*eulRate(1), ...
    eul(2)-h*eulRate(2),eul(3)-h*eulRate(3));
assertNear(dRe,(Rep-Rem)/(2*h),1e-10,'Euler derivative central difference');
assert(strcmp(infoE.derivativeMethod,'central difference') && infoE.isApproximate, ...
    'Euler derivative info is incorrect.');

% Axis-angle derivative for a fixed z-axis and positive angular rate.
axisState = struct('n',[0;0;1],'gamma',0.4);
axisRates = struct('nDot',[0;0;0],'gammaDot',w);
[dRa,infoA] = RotationTensorDerivativeFactory('AxisAngle',axisState,axisRates,h);
Ra = rotationTensorFromAxisAngle(axisState.n,axisState.gamma);
assertNear(dRa,w*Kz*Ra,tol,'Axis-angle derivative');
assert(infoA.isApproximate,'Axis-angle finite difference is approximate.');

% Quaternion derivative for a z-axis rotation.
gamma = 0.4;
q = [cos(gamma/2);0;0;sin(gamma/2)];
qDot = [-0.5*w*sin(gamma/2);0;0;0.5*w*cos(gamma/2)];
[dRq,infoQ] = RotationTensorDerivativeFactory('Quaternion',q,qDot,h);
Rq = rotationTensorFromQuaternion(q);
assertNear(dRq,w*Kz*Rq,tol,'Quaternion derivative');
assert(infoQ.isApproximate,'Quaternion finite difference is approximate.');

% Small-angle derivative is analytic and uses [dphi,dtheta,dpsi].
delta = [0.01;-0.02;0.03]; deltaDot = [0.11;-0.13;w];
[dRs,infoS] = RotationTensorDerivativeFactory('SmallAngles',delta,deltaDot);
expectedSmall = [0 -deltaDot(3) deltaDot(2); ...
    deltaDot(3) 0 -deltaDot(1); -deltaDot(2) deltaDot(1) 0];
assertNear(dRs,expectedSmall,1e-12,'Small-angle analytic derivative');
assert(infoS.isApproximate && strcmp(infoS.derivativeMethod,'analytic'), ...
    'Small-angle derivative info is incorrect.');

% Transformation-matrix derivative: input Tdot must be tangent to SO(3).
R = [cos(gamma) -sin(gamma) 0; sin(gamma) cos(gamma) 0;0 0 1];
dR = w*Kz*R;
T = R.'; dT = dR.';
dRfromT = RotationTensorDerivativeFactory('TransformationMatrix',T,dT);
assertNear(dRfromT,dR,1e-12,'Transformation-matrix derivative');

% Tangency conditions and validation guards.
assertThrows(@() RotationTensorDerivativeFactory('AxisAngle',axisState, ...
    struct('nDot',[0;0;1],'gammaDot',w)), ...
    'Axis-angle derivative rejects non-tangent nDot');
assertThrows(@() RotationTensorDerivativeFactory('Quaternion',q, ...
    [1;0;0;0]), 'Quaternion derivative rejects non-tangent qDot');
assertThrows(@() RotationTensorDerivativeFactory('TransformationMatrix',T, ...
    eye(3)), 'Transformation-matrix derivative rejects invalid tangent');
assertThrows(@() RotationTensorDerivativeFactory('Euler',eul,eulRate,0), ...
    'Derivative factory rejects zero step size');
assertThrows(@() RotationTensorDerivativeFactory('Unknown',eul,eulRate), ...
    'Derivative factory rejects unknown method');
end

%% CHAPTER 4: ROTATIONAL DERIVATIVES AND LINEAR MOTION
function testChapter4RotationalAndLinearDerivatives()
alpha = 0.37;
Tca = [cos(alpha) -sin(alpha) 0; sin(alpha) cos(alpha) 0;0 0 1];
% Physically admissible tangent derivative of a passive DCM.
dTca = -[0 -0.31 0;0.31 0 0;0 0 0]*Tca;
Tdc = [1 0 0;0 0 -1;0 1 0];
x = [1.2;-0.7;2.1]; dx = [0.2;0.3;-0.4];

expectedVector = Tdc*(dx + (-dTca*Tca.')*x);
gotVector = rotationalTimeDerivativeVector(x,dx,Tca,dTca,Tdc);
assertNear(gotVector,expectedVector,1e-12, ...
    'rotationalTimeDerivativeVector full expression');

% Rank-2 test uses a nonsymmetric X so the transpose in X*K'' is observable.
X = [2 0.3 -0.1;0.2 1 0.4;-0.5 0.1 0.7];
dX = [0.1 0.2 0.0;-0.1 0.3 0.2;0.4 -0.2 0.1];
Kca = (-dTca*Tca.');
expectedTensor = Tdc*(dX + Kca*X + X*Kca.')*Tdc.';
gotTensor = rotationalTimeDerivativeTensor(X,dX,Tca,dTca,Tdc);
assertNear(gotTensor,expectedTensor,1e-12, ...
    'rotationalTimeDerivativeTensor including transpose term');

% Verify that omitting the transpose would be detected by this test fixture.
wrongTensor = Tdc*(dX + Kca*X + X*dTca*Tca)*Tdc.';
assert(norm(expectedTensor-wrongTensor,'fro')>1e-3, ...
    'Rank-2 derivative fixture is not sufficiently discriminating.');

% Identity-frame special cases and wrappers.
assertNear(rotationalTimeDerivativeVector(x,dx,eye(3),zeros(3),eye(3)), ...
    dx,1e-12,'rotational vector derivative identity case');
v = linearVelocity(x,dx,eye(3),zeros(3),eye(3));
a = linearAcceleration(dx,[0.1;0.2;0.3],eye(3),zeros(3),eye(3));
assertNear(v,dx,1e-12,'linearVelocity wrapper');
assertNear(a,[0.1;0.2;0.3],1e-12,'linearAcceleration wrapper');

% A pure frame conversion should rotate the derivative components.
R = TM_BG(0.4,-0.1,0.2).';
assertNear(rotationalTimeDerivativeVector(x,dx,eye(3),zeros(3),R), ...
    R*dx,1e-12,'rotational vector derivative output-frame conversion');
end

%% CHAPTER 4: ANGULAR VELOCITY AND EULER TRANSFORMATION
function testChapter4AngularVelocity()
w = 0.7; gamma = 0.4;
Kz = [0 -1 0;1 0 0;0 0 0];
R = [cos(gamma) -sin(gamma) 0;sin(gamma) cos(gamma) 0;0 0 1];
dR = w*Kz*R;
expectedOmega = w*Kz;

[Omega,omegaInfo] = angularVelocityTensor(R,dR);
assertNear(Omega,expectedOmega,1e-11,'angularVelocityTensor definition');
assert(norm(Omega+Omega.','fro')<1e-12, ...
    'angularVelocityTensor output is not skew-symmetric.');
assert(omegaInfo.usedSkewProjection && omegaInfo.skewResidualAfterProjection<1e-12, ...
    'angularVelocityTensor info is incorrect.');
assertNear(angularVelocityVector(Omega),[0;0;w],1e-12, ...
    'angularVelocityVector extraction');

% The full orientation/rate-to-angular-velocity pipeline for every method.
% Euler case.
eul = [0.4;-0.2;0.3]; eulRates = [0.2;-0.1;0.15];
[Oe,Re,De,ie] = angularVelocityTensorFromInput('Euler',eul,eulRates,1e-6);
assertNear(Oe,De/Re,2e-7,'Euler angular-velocity input pipeline');
assert(isequal(size(Re),[3 3]) && isequal(size(De),[3 3]) && ...
    strcmp(ie.method,'Euler'),'Euler angular-velocity pipeline outputs');

% Axis-angle case.
sa = struct('n',[0;0;1],'gamma',gamma);
ra = struct('nDot',[0;0;0],'gammaDot',w);
[Oa,~,~,ia] = angularVelocityTensorFromInput('AxisAngle',sa,ra,1e-6);
assertNear(Oa,expectedOmega,3e-6,'Axis-angle angular-velocity input pipeline');
assert(strcmp(ia.method,'AxisAngle'),'Axis-angle pipeline info');

% Quaternion case.
q = [cos(gamma/2);0;0;sin(gamma/2)];
qDot = [-0.5*w*sin(gamma/2);0;0;0.5*w*cos(gamma/2)];
[Oq,~,~,iq] = angularVelocityTensorFromInput('Quaternion',q,qDot,1e-6);
assertNear(Oq,expectedOmega,3e-6,'Quaternion angular-velocity input pipeline');
assert(strcmp(iq.method,'Quaternion'),'Quaternion pipeline info');

% Small-angle case at the zero perturbation.
[Os,~,~,is] = angularVelocityTensorFromInput('SmallAngles',zeros(3,1),[0;0;w]);
assertNear(Os,expectedOmega,1e-12,'Small-angle angular-velocity pipeline');
assert(is.isApproximate,'Small-angle pipeline must be marked approximate.');

% Transformation-matrix case.
T = R.'; dT = dR.';
[Ot,~,~,it] = angularVelocityTensorFromInput('TransformationMatrix',T,dT);
assertNear(Ot,expectedOmega,1e-12,'Transformation-matrix angular-velocity pipeline');
assert(strcmp(it.method,'TransformationMatrix'),'Transformation-matrix pipeline info');

% Euler transformation theorem.
DBx = [0.3;-0.1;0.2]; x = [1;2;-1];
DAx = eulerTransformationVector(DBx,Omega,x);
assertNear(DAx,DBx+Omega*x,1e-12,'eulerTransformationVector');

% Angular-velocity composition for tensor and vector representations.
Ocb = [0 -0.2 0;0.2 0 0;0 0 0];
assertNear(angularVelocityComposition(Ocb,Omega),Ocb+Omega,1e-12, ...
    'angularVelocityComposition tensor form');
assertNear(angularVelocityComposition([0;0;0.2],[0;0;0.7]), ...
    [0;0;0.9],1e-12,'angularVelocityComposition vector form');

% Invalid skew/tensor and input-pair guards.
assertThrows(@() angularVelocityVector(eye(3)), ...
    'angularVelocityVector rejects a non-skew matrix');
assertThrows(@() angularVelocityComposition(eye(3),Omega), ...
    'angularVelocityComposition rejects non-skew tensor');
assertThrows(@() angularVelocityComposition([1;2;3],Omega), ...
    'angularVelocityComposition rejects mixed representations');
assertThrows(@() eulerTransformationVector(DBx,eye(3),x), ...
    'eulerTransformationVector rejects non-skew Omega');
assertThrows(@() angularVelocityTensor(diag([1 1 -1]),zeros(3),false), ...
    'angularVelocityTensor rejects an improper rotation tensor');
end

%% CHAPTER 4: EULER, QUATERNION AND DCM KINEMATICS
function testChapter4AttitudeKinematics()
tol = 2e-10;
eul = [0.4;-0.2;0.3];
Tbg = TM_BG(eul(1),eul(2),eul(3));

% Euler extraction from DCM and Euler-angle to quaternion conversion.
[eulRecovered,info] = eulerAnglesFromDCM(Tbg);
assertNear(wrapAngle(eulRecovered-eul),zeros(3,1),tol, ...
    'eulerAnglesFromDCM extraction');
assert(~info.isNearGimbalLock,'eulerAnglesFromDCM incorrectly reports near gimbal lock.');
q1 = eulerAnglesToQuaternion(eul);
q2 = eulerAnglesToQuaternion(eul(1),eul(2),eul(3));
assertNear(q1,q2,tol,'eulerAnglesToQuaternion input forms');
assertNear(norm(q1),1,tol,'Euler-generated quaternion unit norm');
assertNear(rotationTensorFromQuaternion(q1),Tbg.',tol, ...
    'Euler/quaternion rotation convention');

% Euler-angle kinematics must map back to the supplied body rates.
bodyRates = [0.1;-0.2;0.3];
eulerRates = eulerAngleKinematicsRHS(eul,bodyRates);
phi = eul(3); theta = eul(2);
M = [1 0 -sin(theta); ...
     0 cos(phi) sin(phi)*cos(theta); ...
     0 -sin(phi) cos(phi)*cos(theta)];
bodyRatesRecovered = M*[eulerRates(3);eulerRates(2);eulerRates(1)];
assertNear(bodyRatesRecovered,bodyRates,1e-12, ...
    'eulerAngleKinematicsRHS inverse rate mapping');

% Quaternion kinematics at identity and norm-preserving tangent condition.
q0 = [1;0;0;0]; rates = [0.1;0.2;0.3];
qDot0 = quaternionKinematicsRHS(q0,rates);
assertNear(qDot0,[0;0.05;0.1;0.15],1e-12, ...
    'quaternionKinematicsRHS identity quaternion');
qDot = quaternionKinematicsRHS(q1,bodyRates);
assertNear(q1.'*qDot,0,1e-12, ...
    'Quaternion kinematics must be tangent to the unit sphere');

% Optional quaternion norm correction must add the documented term.
qNonUnit = 1.2*q1; gain = 2.5;
qDotNoCorrection = quaternionKinematicsRHS(qNonUnit,bodyRates,0);
qDotCorrected = quaternionKinematicsRHS(qNonUnit,bodyRates,gain);
assertNear(qDotCorrected-qDotNoCorrection, ...
    gain*(1-qNonUnit.'*qNonUnit)*qNonUnit,1e-12, ...
    'Quaternion norm correction term');

% Quaternion normalization and its invalid zero-vector guard.
qNormalized = quaternionNormalization(3*q1);
assertNear(norm(qNormalized),1,1e-12,'quaternionNormalization unit norm');
assertNear(abs(qNormalized.'*q1),1,1e-12, ...
    'quaternionNormalization direction preservation');
assertThrows(@() quaternionNormalization(zeros(4,1)), ...
    'quaternionNormalization rejects zero quaternion');

% DCM kinematics: dT = -Omega*T and dR = dT transpose.
T = TM_BG(0.2,-0.1,0.3);
bodyRates = [0.12;-0.08;0.21];
p = bodyRates(1); q = bodyRates(2); r = bodyRates(3);
Omega = [0 -r q;r 0 -p;-q p 0];
[dT,dR] = dCMKinematicsRHS(T,bodyRates);
assertNear(dT,-Omega*T,1e-12,'dCMKinematicsRHS dT');
assertNear(dR,dT.',1e-12,'dCMKinematicsRHS dR');

% Orthogonality correction should improve a slightly perturbed DCM.
Tpert = eye(3); Tpert(1,2) = 1e-3;
errBefore = norm(Tpert*Tpert.'-eye(3),'fro');
Tcorrected1 = dcmOrthogonalityCorrection(Tpert);
Tcorrected3 = dcmOrthogonalityCorrection(Tpert,3);
errAfter1 = norm(Tcorrected1*Tcorrected1.'-eye(3),'fro');
errAfter3 = norm(Tcorrected3*Tcorrected3.'-eye(3),'fro');
assert(errAfter1<errBefore && errAfter3<errAfter1, ...
    'dcmOrthogonalityCorrection did not reduce orthogonality error as expected.');
assert(det(Tcorrected1)>0 && det(Tcorrected3)>0, ...
    'dcmOrthogonalityCorrection did not preserve positive determinant.');

% Singular and malformed-input guards.
assertThrows(@() eulerAnglesFromDCM(TM_BG(0,pi/2,0)), ...
    'eulerAnglesFromDCM gimbal-lock guard');
assertThrows(@() eulerAngleKinematicsRHS([0;pi/2;0],[0.1;0.2;0.3]), ...
    'eulerAngleKinematicsRHS gimbal-lock guard');
assertThrows(@() dcmOrthogonalityCorrection(diag([1 1 -1])), ...
    'dcmOrthogonalityCorrection rejects negative determinant');
assertThrows(@() quaternionKinematicsRHS(zeros(4,1),[0;0;0]), ...
    'quaternionKinematicsRHS rejects zero quaternion');
end

%% EXISTING TEST SUITES, SETUP AND DEMO SMOKE TESTS
function testIntegrationAndExistingSuites()
% Existing Chapter 3 test suite (returns a result structure).
if exist('testChapter3Functions','file') == 2
    r3 = testChapter3Functions();
    assert(isstruct(r3) && isfield(r3,'failed') && r3.failed==0, ...
        'testChapter3Functions reported a failure.');
else
    error('testChapter3Functions.m was not found.');
end

% Existing Chapter 4 runner is checked for availability. Its current path
% calculation assumes it is inside a Tests subfolder, whereas this uploaded
% ZIP stores files at its root. The comprehensive suite above supersedes it.
if exist('runAllTests','file') ~= 2
    error('runAllTests.m was not found.');
end

% Setup function must be callable from the extracted folder.
if exist('setupPackage','file') == 2
    setupPackage();
else
    error('setupPackage.m was not found.');
end

% Demo is a non-interactive smoke test; it should complete without an error.
if exist('demoChapter3','file') == 2
    demoChapter3();
else
    error('demoChapter3.m was not found.');
end
end

%% LOCAL HELPERS
function p = sampleParameters()
p = struct();
p.epsilon = deg2rad(23.44);
p.xi = deg2rad(12.5);
p.longitude = deg2rad(41.2);
p.latitude = deg2rad(35.7);
p.longitude0 = deg2rad(46.3);
p.latitude0 = deg2rad(38.1);
p.yaw = deg2rad(42);
p.pitch = deg2rad(-7);
p.roll = deg2rad(11);
p.alpha = deg2rad(5.5);
p.beta = deg2rad(-2.2);
p.alpha_total = deg2rad(8.4);
p.aero_roll = deg2rad(16);
p.heading = deg2rad(73);
p.flight_path = deg2rad(4.5);
end

function assertProperRotation(R,tol,label)
[ok,metrics] = CheckRotationMatrix(R,tol);
assert(ok,sprintf('%s is not a proper rotation (orthogonality error %.3g, determinant %.12g).', ...
    label,metrics.orthogonalityError,metrics.determinant));
end

function assertNear(actual,expected,tol,label)
if ~isequal(size(actual),size(expected))
    error('%s failed: output size does not match expected size.',label);
end
err = norm(actual(:)-expected(:));
assert(err <= tol,sprintf('%s failed: error %.6g exceeds tolerance %.6g.', ...
    label,err,tol));
end

function assertThrows(f,label)
threw = false;
try
    f();
catch
    threw = true;
end
assert(threw,sprintf('%s: expected an error, but no error was raised.',label));
end

function a = wrapAngle(a)
a = atan2(sin(a),cos(a));
end

