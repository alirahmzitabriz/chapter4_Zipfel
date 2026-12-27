function results = testChapter3Functions()
%TESTCHAPTER3FUNCTIONS Verification suite for the Zipfel Chapter 3 toolbox.
%   Run this file from its folder or after adding the folder to the MATLAB path.
%   All test angles are in radians.

fprintf('\nZipfel Chapter 3 coordinate toolbox tests\n');
fprintf('-----------------------------------------\n');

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

tol = 1e-10;
checks = {};

% 1) Every elementary matrix must be a proper orthogonal rotation.
matrices = {TM_IH(p.epsilon), TM_EI(p.xi), TM_GE(p.longitude,p.latitude), ...
    TM_BG(p.yaw,p.pitch,p.roll), TM_BS(p.alpha), TM_SB(p.alpha), ...
    TM_WS(p.beta), TM_WB(p.alpha,p.beta), TM_BR(p.aero_roll), ...
    TM_RB(p.aero_roll), TM_RA(p.alpha_total), TM_AR(p.alpha_total), ...
    TM_AB(p.alpha_total,p.aero_roll), TM_VG(p.heading,p.flight_path), ...
    TM_LE(p.longitude0,p.latitude0), TM_BL(p.yaw,p.pitch,p.roll), ...
    TM_VL(p.heading,p.flight_path), ...
    TM_LG(p.longitude0,p.latitude0,p.longitude,p.latitude)};
for k = 1:numel(matrices)
    [ok, metrics] = CheckRotationMatrix(matrices{k}, tol);
    if ~ok
        error('testChapter3Functions:BadRotation', ...
            'Matrix %d is not a proper rotation (orthErr=%g, det=%g).', ...
            k, metrics.orthogonalityError, metrics.determinant);
    end
end
checks{end+1} = 'All elementary transformations are orthogonal with det=+1';

% 2) The explicit aircraft-wind composition must match Eq. (3.18).
T_WB_composed = ComposeFrameMatrices(TM_WS(p.beta), TM_SB(p.alpha));
assert(norm(T_WB_composed - TM_WB(p.alpha,p.beta),'fro') < tol);
checks{end+1} = 'Aircraft wind transform composes through stability axes';

% 3) The missile aeroballistic transform must compose through R.
T_AB_composed = ComposeFrameMatrices(TM_AR(p.alpha_total), TM_RB(p.aero_roll));
assert(norm(T_AB_composed - TM_AB(p.alpha_total,p.aero_roll),'fro') < tol);
checks{end+1} = 'Missile aeroballistic transform composes through R';

% 4) Euler angle extraction and reconstruction.
angles = EulerAnglesFromTM(TM_BG(p.yaw,p.pitch,p.roll));
T_rebuilt = EulerTM(angles(1),angles(2),angles(3));
assert(norm(T_rebuilt-TM_BG(p.yaw,p.pitch,p.roll),'fro') < tol);
checks{end+1} = 'Euler angles reconstruct the body/geographic matrix';

% 5) General route composition and inverse relation.
[T_BH, routeBH] = CoordinateTransform('H','B',p,'G');
T_expected = ComposeFrameMatrices(TM_BG(p.yaw,p.pitch,p.roll), ...
    TM_GE(p.longitude,p.latitude), TM_EI(p.xi), TM_IH(p.epsilon));
assert(norm(T_BH-T_expected,'fro') < tol);
T_HB = CoordinateTransform('B','H',p,'G');
assert(norm(T_HB*T_BH-eye(3),'fro') < tol);
assert(isequal(routeBH, {'H','I','E','G','B'}));
checks{end+1} = 'General H-to-B route and inverse are consistent';

% 6) Body -> wind route must include the stability coordinate system.
[T_WB_graph, routeBW] = CoordinateTransform('B','W',p,'G');
assert(norm(T_WB_graph-TM_WB(p.alpha,p.beta),'fro') < tol);
assert(isequal(routeBW, {'B','S','W'}));
checks{end+1} = 'General B-to-W route explicitly includes S';

% 7) Local-level transforms and the geographic/local-level relation.
T_sameLocation = TM_LG(p.longitude,p.latitude,p.longitude,p.latitude);
assert(norm(T_sameLocation-eye(3),'fro') < tol);
T_BL_graph = CoordinateTransform('L','B',p,'L');
assert(norm(T_BL_graph-TM_BL(p.yaw,p.pitch,p.roll),'fro') < tol);
T_B_from_G_via_L = CoordinateTransform('G','B',p,'L');
T_B_from_G_expected = ComposeFrameMatrices(TM_BL(p.yaw,p.pitch,p.roll), ...
    TM_LE(p.longitude0,p.latitude0), TM_GE(p.longitude,p.latitude).');
assert(norm(T_B_from_G_via_L-T_B_from_G_expected,'fro') < tol);
checks{end+1} = 'Local-level fixed-anchor transforms and L-reference branch work';

% 8) The missile path must explicitly include R.
[T_AB_graph, routeBA] = CoordinateTransform('B','A',p,'G');
assert(norm(T_AB_graph-TM_AB(p.alpha_total,p.aero_roll),'fro') < tol);
assert(isequal(routeBA, {'B','R','A'}));
checks{end+1} = 'General B-to-A route explicitly includes R';

% 9) Vector norm and inverse conversion.
v = [12.4; -3.1; 0.8];
T = CoordinateTransform('G','W',p,'G');
vW = TransformVector(T,v);
vG = TransformVector(T.',vW);
assert(abs(norm(vW)-norm(v)) < tol);
assert(norm(vG-v) < tol);
checks{end+1} = 'Vector transformation preserves norm and inverts correctly';

% 10) Required UI parameter list.
required = RequiredTransformAngles('B','W','G');
assert(isequal(required, {'alpha','beta'}));
checks{end+1} = 'Required angle reporting follows the selected route';

for k = 1:numel(checks)
    fprintf('[PASS] %s\n', checks{k});
end
fprintf('\nAll %d test groups passed.\n\n', numel(checks));
results = struct('passed',numel(checks),'failed',0,'checks',{checks});
end

