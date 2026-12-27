# Review against Zipfel (2014), third edition
- Chapter 3: checked matrix forms against equations 3.11–3.19, 3.25, 3.28–3.29. The local-level anchor is a project convention; omitted graph angles still default to zero for backward compatibility.
- Chapter 4: equations 4.36–4.37 (pp.117–118) require K=T*dT transpose=-dT*T transpose; added rotation and tangent validation. Equations 4.40 and 4.43 define velocity and acceleration.
- Equations 4.47, 4.50 and 4.51: angular velocity and transport; added rank-two transport as a derivation.
- Equation 4.66 (p.133): printed sign conflicts with passive DCM convention, Eq.4.50 and quaternion Eq.4.77. Retained negative sign based on differentiating vB=T*vI for a fixed inertial vector. Corrected stale regression test.
- Corrected two stale finite-difference metadata assertions. Physical tests now contribute to aggregate results.
- Aircraft graphics package is independent; removed dependency on rotationTensorFromTransformationMatrix, corrected fixed reference labels and view limits.
- MATLAB/Octave unavailable: no MATLAB execution or graphics verification. Not a complete implementation of every chapter example or a validated flight simulator. Earlier audit reports are historical.
