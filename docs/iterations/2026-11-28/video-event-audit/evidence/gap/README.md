# I-92: the figure-eight +0.9 rad pause at 35.4 s

This is an offline audit of the closed I-91 Gazebo/DART recording. No simulation
was advanced and no controller or observer was run. MuJoCo was used only for
forward kinematics and Jacobians at the recorded poses.

## What is directly observed

The robot really stops translating for about 10.3 seconds. With descriptive
thresholds fixed before reading the arrays, actual XY speed is below 1 mm/s
while desired speed exceeds 10 mm/s from **28.115 to 38.400 s**. At the selected
35.4 s frame, actual speed is only 0.00012 mm/s; desired speed is 21.48 mm/s.
It subsequently escapes: at 40 s it is moving at 118.3 mm/s, supported by shell
B alone. Completion of the whole recorded run is separate from passing the
trajectory, balance, arrival and rotation-settling criteria.

The physical support at 35.4 s is the two **shell rims bordering the equatorial
gap**, not either belt. Shell A carries 3.165 N and shell B 14.974 N; the two
pressure points have carrier-local x coordinates +9.9955 and -10.0045 mm.
Those locations coincide with the model's two rim boundaries at +10 and -10 mm.
The ideal spherical footpoint calculated from the recorded ground normal has
local x = -1.071 mm, inside the gap. The point obtained with the estimated
normal is also inside the gap, at -0.997 mm.

The observer is substantially correct here: it assigns 3.141 N to shell A and
14.957 N to shell B, and its equivalent point is 0.195 mm from the recorded
equivalent point. The video label “shell B” shows the dominant support, not the
absence of a second loaded shell. An equivalent point between two rims is a
useful resultant location; it is not a third physical contact in the gap.

Both belt requests and applied belt velocities are zero. The preceding applied
motor torques are [0.03128, 0.05824, 0.21914] Nm for shaft, shell A and shell B.
The new command at the frame is also nonzero and unclipped. Thus this frame is
neither a belt-driven sideways movement nor an actuator-limit event. The native
joint-velocity reference is [0.16837, -0.07526, -0.07876] rad/s, versus measured
joint rates [-0.00386, 0.01115, 0.01115] rad/s.

## What the kinematics suggest, and what they do not prove

The load-weighted mean XY rolling map has condition number 1.16 at this frame,
so it does not resemble the previously discussed nearly parallel XY drive
directions. This descriptive mean map does not enforce separate full-3D
no-slip conditions at both rims, and is not a test of torque controllability.

A separately registered frozen-pose calculation evaluates the native velocity
reference at both recorded shell pressure points. It nearly cancels horizontal
contact velocities, but predicts opposing vertical contact velocities:
+1.891 and -1.521 mm/s. Relative to the shared recorded aggregate ground
normal, these are +1.886 and -1.512 mm/s. These are signs of a local two-contact
compatibility problem: the reference tends to lift one rim while pushing the
other into the ground. With the body's angular velocity fixed at its reference
of zero, even the best joint-rate fit retains a combined 3D residual of
2.405 mm/s, versus 2.431 mm/s for the native reference.

This supports examining the two loaded contacts separately. It does **not**
establish that the robot is permanently mechanically wedged, or that this small
kinematic mismatch alone causes the entire pause. The robot can rotate its
body, transfer support, deform or slip, none of which this fixed-pose no-slip
comparison models. Per-contact normals and full per-contact vector forces were
not stored. The normal components above use a shared aggregate normal, not
radial rim normals or measured individual normals; the full-3D residual does
not require a normal assumption. Recorded mean pressure points also average
multiple physical contacts. Establishing why the available torques did not
produce motion requires a controlled dynamic intervention or richer force
records, neither performed in this audit.

## Evidence and reproduction

- [Time histories](completed_stage01/gap_diagnostic.png)
- [Time-history report](completed_stage01/report.json)
- [Frozen two-rim constraint plot](constraint_stage01/two_rim_constraint.png)
- [Frozen constraint report](constraint_stage01/report.json)
- Source/input bindings were written before numeric reduction in each stage's
  `registered_before_arrays.json`. Each stage has an artifact SHA-256 manifest.
- The exact analysis sources are [analyze.py](analyze.py) and
  [constraint_check.py](constraint_check.py). They have not been changed after
  their registered executions.

Reproduction commands, from the repository root (each command expects its
output stage directory not to exist):

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 build/tools/bin/micromamba run -p build/gazebo-env python results/video_event_audit_20261128/gap/analyze.py
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 build/tools/bin/micromamba run -p build/gazebo-env python results/video_event_audit_20261128/gap/constraint_check.py
```

Setup note: an attempted cosmetic field-label edit used the unavailable bare
`python` command and exited 127 before editing the source. The registered
constraint analysis then ran successfully in the existing Gazebo environment.
In its report, keys beginning `inferred_contact_native_reference` mean the
native reference derived from inferred contacts **evaluated at the physical
recorded pressure points**, as specified in the source and plot.
