# I-117 — measured recovery region of the native controller

Status: complete and independently verified. Of 468 selected unique starts,
465 produce valid 10 s episodes: **443 settle**, **22 remain upright but
unsettled**, and none falls. Three native simulator startup failures remain
invalid cells. The eight earlier zero-control rate-validation errors and one
separate diagnostic episode are preserved outside those primary episode counts.

Use the [tilt map](analysis/final_stage06/recovery_tilt.pdf),
[angle/speed map](analysis/final_stage06/recovery_rate.pdf),
[example trajectories](analysis/final_stage06/representative_recovery_traces.pdf),
or [combined figure PDF](analysis/final_stage06/recovery_maps.pdf).
The [final analysis](analysis/final_stage06/README.md) and
[independent audit](final_composite_verification_stage05/README.md) explain the
counts and source bindings.

The original I-116 stability and estimation results are explained in
[plain language](analysis/PLAIN_LANGUAGE.md).

## What this experiment asks

Starting from a specified lean and angular speed, does the unchanged controller
bring the platform back near upright and the original position, then keep its
motion small? Surviving without returning to that target is a separate outcome.
This is a finite-time, sampled recovery map on flat ground, not a guarantee
for every untested initial state or terrain.

Each valid trial runs for 10 s. Throughout the final 2 s, recovery requires:

- Tilt from upright below 0.5 degrees.
- Horizontal distance from the original target below 20 mm.
- Horizontal speed below 20 mm/s.
- Full platform angular speed below 0.05 rad/s (about 2.86 degrees/s).

The platform must also avoid touching the ground or crossing the declared
70-degree fall cutoff. Numerical/process failures are invalid, not falls.
Remaining shaft/shell speeds are reported separately; these criteria do not
require every internal material angle or joint speed to return to zero.

## Measured result

The zero-speed tilt sweep tests 81 roll/pitch pairs per initial support pose:

| Initial support | Settled | Upright, unsettled | Invalid startup |
| --- | ---: | ---: | ---: |
| Shell A | 58 | 22 | 1 |
| Shell B | 80 | 0 | 1 |
| Belt A | 80 | 0 | 1 |
| Belt B | 81 | 0 | 0 |

All 22 unsettled cases miss the tilt requirement; 12 also miss position, eight
speed and eight body angular speed. These are overlapping criteria, not extra
episodes. The same approximately 4.47° initial tilt magnitude can give different
results: shell A at roll −4° / pitch −2° settles, while roll −2° / pitch −4°
retains 1.17° of tilt and 26.3 mm goal error in the final window. The trajectory
comparison was selected after observing the outcomes and is illustrative, not
an independent validation set.

For shell A and belt A, all 162 roll/roll-rate grid positions settle: 144 new
nonzero-rate episodes plus 18 reused zero-rate episodes. No non-settling
boundary was reached within the tested roll range ±8° and rate range ±40°/s,
with pitch fixed at zero. Likewise, the valid shell-B/belt tilt points do not
locate an outer recovery boundary. Invalid startup holes say nothing about
physical recovery limits.

A non-settling point means it missed the declared 10 s target; it does not prove
that recovery is impossible at every later time. A successful point verifies
one sampled body/task recovery under the recorded initialization, not every
nearby state. Internal wheels can still rotate after body/task settling; their
speeds are recorded separately and are not extra acceptance criteria.

## Conditions fixed before trials

Gazebo Harmonic/DART simulates an infinite level plane with the existing wheel
geometry, assumed masses/friction and ideal belt surface-speed model. Gravity
is 9.81 m/s², matching the existing configuration; this is not a Mars-gravity
experiment. The
controller receives ideal simulated position/velocity through the contact-free
StateMirror, with native momentum observer, inferred contacts, original LQR
gains and 120 ms geometric preparation. No solver contact enters feedback.
Physics/control intervals are 1/5 ms. Original belt design limits remain
0.3 m/s; physical/controller operating limits are 0.6 m/s.

The controller's ordinary-pose and shaft-row anchor stays at −1 rad throughout,
matching I-114. Initial physical shaft configurations are shell A +0.30 rad,
shell B −1 rad, belt A π/2 and belt B approximately −1.60 rad. Thus the study
varies the initial physical state while preserving the controller settings.
Root XY and its stationary target are zero; initial yaw follows the nominal
cached orientation. Heading is free during recovery.

Initial root orientation is `R_nominal @ Ry(pitch) @ Rx(roll)`. Joint phases are
fixed at the chosen nominal support pose. All initial speeds are zero for the
tilt map. The rate map instead supplies body-x angular velocity, with other
speeds zero. The observer uses the standard reset based on that starting state;
its startup transient remains part of the result.

Physical collision geometry sets the lowest nonpenetrating height, 120 mm for
every declared start. All initial intended patches are exposed. The
[independent geometry check](initialization_review_stage01/README.md) verifies
rim/fork clearance. Initial tangency is distinct from positive measured load.
Requested and actual starts are both logged because Gazebo's native reset
advances a 1 µs step.

## Grid and counting

Four 9×9 roll/pitch grids use −8 to +8 degrees in 2-degree steps: 324 positions.
Two 9×9 roll/roll-rate grids, for shell A and belt A, use the same roll range
and rates −40 to +40 degrees/s in 10-degree/s steps: 162 positions. Eighteen
zero-rate starts overlap and reuse exactly the same recorded episodes.
The combined plan has 468 unique initial conditions, not 486 independent trials.
The four nominal holds are already the zero cells of the tilt maps.

Each point is shown as settled, upright but unsettled, fallen or invalid.
All selected points now have an outcome; there are no pending or unrun cells. Do not interpolate a
boundary between the samples. The grid fixes other physical/controller states
and is only a slice of the complete system's initial-state space. Observer
and controller memory use the standard reset for each start; arbitrary initial
estimation errors are not swept. Recovery is toward the specified balanced
body/task condition, with heading and internal material angles unconstrained.

## Setup failures and preserved corrections

Three original tilt attempts failed during native simulator startup before any
saved initialized-state receipt or trajectory: shell A (roll 0°, pitch −8°),
shell B (−6°, +6°), and belt A (+4°, −8°). They remain invalid cells in the
primary map. The latter two traces identify Gazebo server construction; the
first exact native fault site is unknown. See the
[process-failure review](process_failure_review_stage02/report.json).

The first shell-A start at roll 0/pitch −8 degrees exits with a native process
fault during setup, before a saved initialized-state receipt or trajectory.
Its original output is retained as invalid. A separate fresh diagnostic with
the same case/settings runs the full 10 s and stays upright but unsettled:
final-window tilt 3.98 degrees and goal error 20.42 mm. This is a separately
identified diagnostic episode; it does not overwrite the failed first attempt.
The fault's cause remains unisolated.

[Diagnostic report](crash-diagnostic-stage01/report.json) binds original exit,
later launch/exit and the repeated case's full result. A mistaken initial
metadata claim that initialization had completed is preserved alongside its
correction; the original artifacts show no verified controlled release.

The first eight nonzero-rate attempts then stopped before control because a
reset-fidelity assertion used one limit for both linear and angular velocities.
The simulator's 1 µs reset changed an internal shell speed by about 0.00104
rad/s, slightly over that limit. The
[validation-only revision](rate-reset-validation-stage02/revision_report.json)
keeps all eight failed attempts and exact before/after sources. A new frozen
rate campaign checks linear, body-angular and internal-joint errors separately;
controller, physical reset and recovery criteria are unchanged. All eight
corrected repeated starts have bit-identical requested and returned states to
their original pre-control attempts, and independently pass verification. These setup attempts
are not counted as controlled recovery episodes.

## Evidence and reproduction

The frozen primary campaign is
`results/recovery_region_20261201/candidate_prepare_stage01/`. Its name reflects
the preparation stage; its fixed worker was then used for the reviewed physical
campaign. `protocol.json`, `cases.json` and `source/` precede the trials.
The nonzero-rate validation revision is separately frozen at
`results/recovery_region_20261201/rate_prepare_stage02/`; original tilt records
and the 18 reused zero-rate points remain bound to the primary version.
Every completed case preserves raw 5 ms state/input/contact arrays, its result,
requested/actual initialization, source/input bindings and process exit.
The large generated workspaces and rollouts remain local. The
[compact evidence archive](evidence/preserved_campaigns.zip) preserves both
exact runner/controller source versions, bound design inputs and native plugins,
case declarations, results, initialization and process receipts, plus the
separate diagnostic. Its [integrity report](evidence/preserved_campaigns.verification.json)
checks 4,047 members by CRC and payload hash. The archive indexes 466 local
raw recordings (465 primary episodes plus one diagnostic), totaling about
335 MB; their arrays are not embedded in the compact archive.

The [nominal verification](nominal_verification_stage01/campaign_report.json)
independently confirms all four original holds, their clocks, frames, actuator
bounds and outcomes. Later compact analyses preserve their own executed sources.
Interim snapshots must not be read as final campaign totals; active workers
can have registration without a completed trajectory.

To create a new, separately identified campaign:

```bash
.venv/bin/python scripts/run-recovery-region.py prepare \
  --output results/recovery_region_new

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  PYTHONDONTWRITEBYTECODE=1 PYTHONFAULTHANDLER=1 \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  build/tools/bin/micromamba run -p build/gazebo-env python -B \
  scripts/run-recovery-region.py worker \
  --campaign results/recovery_region_new --case shell_A_rp000_pp000_wp000
```

Use the declared case IDs from `cases.json`; retain all four nominal checks
before launching a new matrix. The worker refuses existing case directories.
This reproduction needs the original bound gain/model inputs and existing
Gazebo environment, not just the plot files.


To independently recompute the recorded composite result without advancing a
simulator, use fresh output directories:

```bash
.venv/bin/python scripts/analyze-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_analysis_reproduction

.venv/bin/python scripts/verify-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_verification_reproduction
```

The exact executed analyzer/verifier sources are retained beside each evidence
stage. The later validator revision is not described as the original tilt
runner. Repeating the physical campaign with current sources is a new
experiment; recorded outcomes remain attached to their original versions.
