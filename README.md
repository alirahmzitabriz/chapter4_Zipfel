# Aerospace Dynamics — MATLAB Toolkit (Zipfel Chapters 3–4)

A MATLAB educational toolkit for coordinate-frame transformations, rotation representations, rotational kinematics, and attitude propagation. The repository combines the reusable mathematical functions with interactive MATLAB apps and an F-4 Phantom II visualization asset.

The implementation is based on topics from P. H. Zipfel, *Modeling and Simulation of Aerospace Vehicle Dynamics*, 3rd edition. It is an educational implementation and is **not** a certified flight-dynamics simulator or a complete implementation of every example in the textbook.

## Repository contents

```text
.
├── Aircraft_Model/             # F-4 STL model and visualization helpers
│   └── README_AIRCRAFT_MODEL.md # Aircraft model notes
├── pack/                       # Reusable Chapter 3/4 MATLAB functions
│   └── README_PACK.md          # Core package guide
├── main.m                      # Launches the main interactive app
├── rotationTensorApp.m         # Main app: 4.1 Rotation Tensor, 4.2 Kinematics, 4.3 Attitude
├── kinematicsApp.m             # 4.2 prescribed-kinematics interface
├── attitudeApp.m               # 4.3 attitude-propagation interface
├── simulateKinematics.m        # Prescribed body-velocity / angular-rate simulation
├── simulateAttitude.m          # DCM, quaternion, and Euler attitude propagation
├── verifyChapter4.m            # Combined verification entry point
├── test*.m                     # Module and analytic-reference tests
└── CHAPTER4_RELEASE.md         # Release notes, scope, limitations, and manual checks
```

### Documentation

- `README.md`: repository overview and quick start (shown automatically by GitHub).
- `README_APP.md`: interactive application notes and version history.
- `pack/README_PACK.md`: setup, functions, conventions, and tests for the core MATLAB package.
- `Aircraft_Model/README_AIRCRAFT_MODEL.md`: notes for the F-4 model and visualization helpers.
- `CHAPTER4_RELEASE.md`: release scope, verification notes, and known limitations.

## Main capabilities

- Rotation construction using 3–2–1 Euler angles, axis-angle, scalar-first quaternions, small-angle approximations, and transformation matrices.
- Coordinate-frame transformation utilities and a frame-matrix graph.
- Rotational time derivatives, angular-velocity calculations, and linear velocity/acceleration relations.
- Euler-angle, quaternion, and direction-cosine-matrix (DCM) attitude kinematics.
- Interactive visualization and simulation for the Chapter 4.1, 4.2, and 4.3 topics.
- Automated numerical tests and a separate F-4 geometry visualization.

## Requirements

- MATLAB Desktop is required for the graphical apps.
- MATLAB R2020b or newer is recommended. The aircraft-model loader uses MATLAB's `stlread` functionality (identified in the source as available from R2018b); GUI compatibility should still be checked in the MATLAB release used to run the project.
- No GNU Octave compatibility is claimed.

The core Chapter 3 dependencies used by the package, including `EulerTM.m` and `TM_BG.m`, are included in `pack/`. No separate copy of the original Chapter 3 folder should be needed for this archive.

## Quick start

1. Download or clone this repository.
2. In MATLAB, set the Current Folder to the repository root.
3. Launch the interactive application:

   ```matlab
   main
   ```

The main window contains tabs for **4.1 Rotation Tensor**, **4.2 Kinematics**, and **4.3 Attitude**.

To add only the reusable mathematical package to the MATLAB path and run its tests:

```matlab
addpath('pack')
setupPackage
results = runAllTests;
```

## Verification

From the repository root, run the combined verification suite without the GUI smoke test:

```matlab
results = verifyChapter4(false);
all([results.passed])
```

To include the GUI smoke test in MATLAB Desktop:

```matlab
results = verifyChapter4(true);
all([results.passed])
```

The report returned by `verifyChapter4` contains a pass flag, elapsed time, and message for each check. Review the messages rather than relying only on the final logical value. The interactive functions `RotationTensorInput` and `AngularVelocityInput` also require manual use; `runAllTests` reports their availability but does not automate their interactive workflows.

**Validation note:** test scripts are included, but the current archive has not been independently executed in MATLAB as part of preparing this GitHub-ready folder. Run the tests in the target MATLAB installation before describing the repository as fully tested. See `CHAPTER4_RELEASE.md` and `pack/AUDIT_REPORT.md` for additional verification context and known limitations.

## Mathematical conventions

- Core `pack/` angle inputs and angular rates use **radians** and **radians/second**, respectively.
- Euler angles are ordered as `[yaw; pitch; roll]` using the **3–2–1** sequence.
- Body angular-rate components are ordered as `[p; q; r]`.
- Quaternions are scalar-first: `[q0; q1; q2; q3]`.
- Under the associated-coordinate convention, `T_BA` maps components from frame A to frame B, and the corresponding active rotation is `R_BA = T_BA.'`.
- `RotationTensorFactory('SmallAngles', ...)` returns a first-order approximation, `I + [delta]x`; it is not guaranteed to be exactly orthogonal.
- UI units can be selected in the relevant app. The public `simulateAttitude` function accepts initial Euler angles, angular rates, and angular accelerations in degrees, degrees/second, and degrees/second²; the implementation converts them internally to radians.

Always keep the frame mappings and units consistent when combining functions from different modules.

## Scope and limitations

- The Chapter 4.2 module is a **prescribed-kinematics** model. It does not solve force/moment-driven aircraft dynamics and should not be described as a complete 6-DOF flight simulator.
- Attitude propagation is rate-driven; it does not implement sensor fusion.
- Euler-angle histories can wrap and become singular. The attitude module stops its Euler propagation near the configured pitch singularity, while the DCM and quaternion solutions continue.
- The F-4 STL is provided for visualization. Its physical scale and center of gravity are not verified; the default reference origin is the mesh bounding-box center.
- Some mathematical constructions are numerical approximations (for example, selected rotation-parameter derivatives use finite differences). Consult the function documentation and audit report before using them in precision work.

## Reference

P. H. Zipfel, *Modeling and Simulation of Aerospace Vehicle Dynamics*, 3rd edition, AIAA, 2014. The implementation and release notes identify the relevant sections and equation references where applicable.

## License and asset permissions

No software license is included in this repository. Add a license only after deciding the intended reuse permissions for the source code. Before making the repository public, also verify that you have permission to redistribute the included `Aircraft_Model/F-4+Phantom+II.stl` asset and add any required attribution or asset-specific license notice. Do not assume that the textbook or STL asset is covered by a license for this repository.
