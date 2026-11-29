# I-95 — explicit gap posture transfer and reference-effort correction

**Status: completed and analyzed; both opt-in candidates rejected.**
Read the [completed comparison](COMPLETED.md) and
[findings PDF](evidence/analysis/findings_stage01/I95-gap-and-deviation-findings.pdf).
Four 45 s physical runs completed; each candidate improves its targeted event
but fails the fixed paired regression screen. The selected native baseline and
repository defaults remain unchanged. The initial design below is retained as
registered, rather than rewritten to match the outcomes.

The user authorizes work on both the two-rim gap pause and trajectory departure.
Test the proposed mechanisms separately before combining changes. I-94 showed
that releasing the estimator's rim hold shortens the pause but increases tilt
and later oscillation. I-77/I-92 identify a reference-burst contribution to the
straight −1 departure even with correct contact estimation. Other departures,
especially the late eight, have additional unresolved mechanisms.

## Two opt-in changes, with the baseline retained

**G — gap posture transfer.** Retain the native normal estimator and its rim
hold. Using inferred loads, measured motion and known geometry, detect a
persistent two-rim travel stall, choose a consistent exit side, and add a small
bounded, slowly changing posture offset. Return smoothly on support transfer,
recovered motion, stop/reversal, timeout or a safety condition. No terrain or
contact oracle. A posture/reference bound is not a guarantee of physical tilt,
acceleration or stability.

**R — reference effort.** At the current state, reconstruct the native command
as `u(a) = u_zero_joint_reference + a K_joint_reference r`, with scalar
`0 <= a <= 1`. Intersect the five current input bounds and choose the largest
feasible scale, with a declared scale-recovery rule. Modify only the joint-rate
reference; keep measured-rate damping, gains, attitude/position feedback,
holding torque and belt rolling feedforward. When no scalar works, record an
explicit native fallback. This is an instantaneous pre-synchronization
reference constraint, not a dynamic prediction or a global actuator-feasibility
guarantee. Fade and final clipping remain visible.

Existing core files/defaults remain unchanged during the first trials. New
modules are opt-in and applied through result-owned adapters. The G adapter
must export both raw native and actual used attitude references; the R adapter
must export raw and used joint references. Candidate boundary checks validate
the exact declared changes instead of silently claiming unchanged references.

## Initial comparisons

Original Gazebo/DART I-91 B060 setup: original LQR gains and 0.30 m/s design,
0.60 m/s physical/mirror operating belt caps, joint torque bounds
[1.5,0.6,0.6] N m, 5 ms control/1 ms physics, exact simulated body state and
observer-derived contacts. No heading helper, camera, new sensor or live
dynamic forecast.

1. Native versus **G alone**, original eight +0.9 rad/yaw158°, physical45 s
   prefix of the unchanged133 s rough-stress route. This covers the known gap
   and later I-94 regression; it does not reach the goal hold.
2. Native versus **R alone**, original straight −1 rad/yaw113°, full45 s
   moderate route including the original goal hold. This covers the causal
   reference-burst window and stopping behavior.

Require exact all79 original native fields, with a declared shortened terminal
mask only for the eight prefix. Verify each treatment's unchanged initial
history and first effect. Freeze module settings, runner/protocol, sources,
inputs and evaluation gates before launching. Preserve unsuccessful candidates
and setup errors. No simultaneous G+R change in these first comparisons.

## Required benefit and safety before broader testing

G must reduce the sampled gap pause to <=5 s and the25–40s timed-error peak by
at least30%. R must halve the20.4–24s geometric departure peak. Both must meet
paired tracking, tilt, acceleration, rotation, clipping and endpoint
nonregression rules, with declared small engineering allowances. Exact numeric
rules are frozen in the campaign definitions; they are not hardware limits or
stability guarantees. I-91's strict arrival/full-rotation bands remain reported
even when the baseline itself fails them.

Only a feature passing its initial validity, benefit and safety screen proceeds
to conditional broader regression. A local pass permits more testing, not
default adoption or a claim that every departure is solved. Full133s/all-phase
testing and combined-feature interaction must be addressed before any general
fix claim. A failed initial feature stops its conditional branch; any materially
new design requires a new recorded iteration and source freeze.

Implementation and protocol artifacts are local under
`results/gap_recovery_and_reference_20261128/`. This initial question/design will
remain alongside completed results, sources, reports and reproduction commands.
