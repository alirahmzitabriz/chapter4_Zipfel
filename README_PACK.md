# MATLAB Core Package — Coordinate Frames and Aerospace Kinematics

This folder contains reusable MATLAB functions for the coordinate-frame, rotation-tensor, and kinematics calculations used by the main Chapter 3/4 application.

## Setup and tests

From the repository root in MATLAB:

```matlab
addpath('pack')
setupPackage
results = runAllTests;
```

Alternatively, set the MATLAB Current Folder to `pack/` and run:

```matlab
setupPackage
results = runAllTests;
```

`setupPackage` adds this folder and its subfolders to the MATLAB path. The required Chapter 3 functions, including `EulerTM.m` and `TM_BG.m`, are included here; an additional external Chapter 3 folder is not required for this archive.

`runAllTests` runs the comprehensive numerical test suite and the independent physical-kinematics checks. Inspect `results.success`, `results.groupPassed`, and `results.groupMessages` for the overall outcome and any failed group. The interactive functions `RotationTensorInput` and `AngularVelocityInput` are present but still require manual exercise.

## Main function groups

### Rotation construction

```matlab
R = RotationTensorFactory('Euler', [yaw; pitch; roll]);
R = RotationTensorFactory('AxisAngle', n, gamma);
R = RotationTensorFactory('Quaternion', q);       % q = [q0; q1; q2; q3]
R = RotationTensorFactory('SmallAngles', delta);   % first-order approximation
R = RotationTensorFactory('TransformationMatrix', T_BA);
```

Interactive helpers: `RotationTensorInput` and `AngularVelocityInput`.

### Rotational derivatives and linear motion

```matlab
D_A_x_D = rotationalTimeDerivativeVector(x_C, dx_dt_C, T_CA, dT_CA, T_DC);
D_A_X_D = rotationalTimeDerivativeTensor(X_C, dX_dt_C, T_CA, dT_CA, T_DC);
v_BA_D  = linearVelocity(s_BA_C, ds_BA_dt_C, T_CA, dT_CA, T_DC);
a_BA_D  = linearAcceleration(v_BA_C, dv_BA_dt_C, T_CA, dT_CA, T_DC);
```

### Angular velocity and transport

```matlab
state = struct('n', [0; 0; 1], 'gamma', pi/6);
rates = struct('nDot', [0; 0; 0], 'gammaDot', 0.2);
[Omega_BA, R_BA, D_A_R_BA, info] = ...
    angularVelocityTensorFromInput('AxisAngle', state, rates);
omega_BA = angularVelocityVector(Omega_BA);
```

Other utilities include `angularVelocityTensor`, `angularVelocityComposition`, `eulerTransformationVector`, and `eulerTransformationTensor`.

### Attitude kinematics

```matlab
eulerRates = eulerAngleKinematicsRHS([yaw; pitch; roll], [p; q; r]);
q          = eulerAnglesToQuaternion([yaw; pitch; roll]);
qDot       = quaternionKinematicsRHS(q, [p; q; r]);
qUnit      = quaternionNormalization(q);
[dT, dR]   = dCMKinematicsRHS(T_BA, [p; q; r]);
T_corrected = dcmOrthogonalityCorrection(T_BA);
```

See the function-level help comments for argument definitions, output conventions, and optional parameters.

## Conventions and cautions

- Angles are in radians; angular rates are in radians/second.
- Euler angles are ordered `[yaw; pitch; roll]` (3–2–1).
- Body angular rates are ordered `[p; q; r]`.
- Quaternions use scalar-first ordering `[q0; q1; q2; q3]`.
- For the associated-coordinate convention, `T_BA` maps A-frame components to B-frame components and the active rotation is `R_BA = T_BA.'`.
- The small-angle constructor is first-order only and does not generally return an exactly orthogonal matrix.
- The derivative factory uses central finite differences for selected parameterizations; consult its returned metadata and source comments when numerical accuracy matters.

The package supports the project examples and associated equations; it is not a claim of exhaustive coverage of every textbook derivation or a certified aerospace software library.
