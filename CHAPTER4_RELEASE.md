# Aerospace Dynamics — Chapter 4 release candidate

## Start
Set MATLAB Current Folder to the repository root (the folder containing `main.m`). Run `results = verifyChapter4(false)` for the numerical checks, or `results = verifyChapter4(true)` to include the GUI smoke test; inspect `results.passed` and `results.message` for each check. Then run `main` to launch the application. The app source file is `rotationTensorApp.m` in the repository root; there is no separate `RotationTensorApp` subfolder. Desktop MATLAB is required for the graphical interface. The current release candidate still requires verification in the target MATLAB installation.

## Module map and conventions
- 4.1: rotationTensorApp, rotationRepresentations; passive T_BA maps A components to B. Active R=T_BA transpose. Euler sequence 3-2-1; scalar-first quaternion. UI angles may be degrees or radians.
- 4.2: kinematicsApp, simulateKinematics; inertial A, body B. Core inputs SI, UI angular inputs degrees. Prescribed velocity components v_B and body angular rates w_B; no forces or moments.
- 4.3: attitudeApp, simulateAttitude; independent DCM, quaternion and Euler propagation; UI and public function angular inputs degrees. Raw Euler integration stops at abs(cos(pitch))=0.001. Quaternion-derived principal angles may wrap. No sensor fusion.
- pack: shared chapter 3/4 mathematical library; Aircraft_Model: visualization only, STL scale and CG unverified.

## Equations and references
Zipfel, P. H., Modeling and Simulation of Aerospace Vehicle Dynamics, 3rd ed., AIAA, 2014, sections 4.1–4.3, pp.97–144. Transport theorem: Eqs.4.34–4.36; Euler rates: Eq.4.70; quaternion propagation: Eq.4.77. With active R, dR/dt=R skew(w_B); dx_A/dt=R v_B; a_A=R(dv_B/dt+w_B cross v_B). Fixed body point rho: xP=x+R rho; vP=v+R(w cross rho); aP=a+R(alpha cross rho+w cross(w cross rho)). Fixed-point and polynomial input formulas are theoretical derivations. Constant single-axis analytical reference uses elementary right-handed rotation matrices.

## Evidence from user execution of V8 fixed
Rotation and kinematics tests and attitude tests reported passed by user. Earlier GUI smoke passed in v7. Circle, helix, combined rotation, variable angular acceleration and fixed-point scenarios were visually exercised. V8 tolerance study screenshot: maximum DCM/Q difference 2.360e-9 to 1.614e-11 deg; elapsed 0.04495 to 0.06542 s. These are pairwise differences, not absolute accuracy or certified timing. New release tests not yet executed in MATLAB.

## Changes in candidate
Unified verification entry point, independent analytic reference tests, explicit missing Euler samples preserved in log plot, singularity preset duration 6 s, initial attitude viewport oblique and reference labels corrected. Existing public filenames and core library retained to avoid breaking dependencies. Existing light/dark controls retained; themes remain independent and visual parity has not been verified. README_APP.md is historical, this file supersedes its status statements.

## Manual acceptance
Check all three tabs, both themes, camera gestures, playback, export and resizing. In 4.3 choose Pitch singularity and run; Euler stop expected acos(0.001)/(pi/6)=2.99809 s, DCM and quaternion continue. Run tolerance study. Inspect exported MAT files. GUI smoke is limited to 4.2 controls; manual 4.1/4.3 checks remain necessary.

## Next chapter
Freeze this baseline after tests. Keep UI separate from numerical functions. Add dynamics as a separate module with explicit state, environment, forces/moments and integration interfaces; do not treat prescribed kinematics as a force-driven 6-DOF model. Full textbook coverage, independent validation of all library functions, sensor models and production qualification are outside this release.
