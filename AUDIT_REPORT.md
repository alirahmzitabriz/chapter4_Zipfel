# Technical audit – Zipfel Chapter 3/4 MATLAB package

## Scope and evidence
- Reviewed every `.m` file in `pack.zip`, its README, setup and test runners.
- Reviewed `Aircraft_Model.zip`, including `loadF4Model.m` and the supplied F-4 STL.
- Compared the Chapter 4 structure and mathematical conventions against the uploaded course lecture extracts based on Zipfel (2014): Lecture 7 (Section 4.1), Lecture 8 (Section 4.2), and Lecture 9 (Section 4.3).
- The complete textbook PDF was not present in the supplied files or the accessible Library results. Therefore this is a code audit against the available Zipfel-based lecture material, not a page-by-page verification against the complete book. Equations whose typesetting was absent from the lecture text extraction were cross-checked using the stated frame mappings and internal mathematical consistency.

## Changes made
1. **Corrected the DCM kinematic sign convention** in `dCMKinematicsRHS.m`.
   - Explicit convention: `T_BI` maps inertial components to body components, `v_B=T_BI*v_I`; `R_IB=T_BI.'`.
   - `omega_BI_B=[p;q;r]` is the angular velocity of body relative to inertial, expressed in body coordinates.
   - Consistent equations are `Tdot_BI = -skew(omega_BI_B)*T_BI` and `Rdot_IB = R_IB*skew(omega_BI_B)`.
   - The previous implementation used the opposite sign in `Tdot`, inconsistent with the package's scalar-first quaternion equation and the stated body-rate convention.
2. **Corrected derivative accuracy metadata** in `RotationTensorDerivativeFactory.m`.
   - Euler, axis-angle and quaternion derivatives are evaluated by central finite differences. They are now explicitly flagged as numerical approximations.
   - Analytic transformation-matrix derivative remains marked exact; small-angle derivative is analytic within the first-order small-angle model.
3. **Fixed the public test entry point** in `runAllTests.m`.
   - It previously ran only a small legacy test subset, while the README could be read as implying that the complete suite had run.
   - It now calls `runComprehensiveTests` and returns its structured result.
4. **Updated README conventions and instructions** to state the DCM mapping and sign convention and to identify the comprehensive test runner.

## Findings retained / limitations
- `eulerAngleKinematicsRHS` uses the standard 3-2-1 yaw-pitch-roll body-rate mapping and correctly guards the pitch singularity.
- The scalar-first quaternion implementation and Euler-to-quaternion construction are internally consistent with the active body-to-inertial rotation represented by `R_IB`.
- Axis-angle and quaternion rotation constructors use a scalar-first quaternion and a right-handed active rotation convention; input axes/quaternions are required to be unit length.
- `rotationTensorFromSmallAngles` intentionally returns `I+[delta]x`, which is only a first-order approximation and is not exactly orthogonal. This must not be passed to algorithms that require an exact SO(3) matrix without treating it as approximate.
- `angularVelocityTensor` projects the computed matrix onto its skew-symmetric part. This can suppress small numerical residuals, but a large pre-projection residual should be treated as a diagnostic rather than silently accepted.
- The package contains attitude **right-hand sides** (ODE functions), but it does not yet provide complete time-integration wrappers for DCM/Euler/quaternion histories, a controlled adaptive integrator, or a full propagation comparison example.
- Section 4.1 coverage is not exhaustive: a dedicated inverse extraction routine for axis-angle and a dedicated tetragonal-symmetry example/function are not clearly supplied. The general axis-angle constructor covers the basic representation, not every book example.
- The uploaded course material's Section 4.2 includes rotational time derivatives, linear velocity/acceleration, angular velocity and Euler transformation. The code has corresponding functions, but some APIs expose tensor-level algebra rather than the book's worked examples as ready-to-run scripts.
- `Aircraft_Model.zip` is a separate visualization asset. `loadF4Model.m` maps the STL coordinates to its declared body axes using a matrix with determinant +1. Its default origin is the STL bounding-box center, explicitly not a verified CG. The axis convention (+X forward, +Y right, +Z down) must be reconciled with the flight-dynamics frame used by the Chapter 3/4 equations before coupling the model to attitude outputs.
- The model loader relies on MATLAB `stlread` returning a `triangulation` object. Compatibility with older/newer MATLAB releases and App Designer `UIAxes` should be tested in the target MATLAB version.

## Verification status
- Static inspection and mathematical consistency checks were performed.
- MATLAB and GNU Octave were not installed in the review environment; therefore the modified MATLAB test suite was **not executed**. No claim is made that the package passes runtime tests.
- Run in MATLAB after extraction: `results = runAllTests;`. Confirm `results.success == true`, inspect all group messages, then manually test the interactive input functions and the F-4 visualization.
