# Proposed next experiment: a finite-time recovery map

Status: **proposed, not implemented or run in I-116**. This is the experiment
needed before adding a recovery-region plot to the poster. The current saved
Mars trajectory is one moving initial condition, not a region-of-attraction
study. A local LQR ellipsoid alone cannot fill that gap.

## Question and system

For the unchanged native N controller, how does recovery depend on initial
tilt, angular rate and the initially loaded surface? Use a stationary position
reference so the target is an equilibrium set, not a moving trajectory.
Free heading and shell material phases make convergence to a single full-state
point an inappropriate requirement; define the regulated balance/position set
and separately report remaining joint motion.

Use Gazebo Harmonic/DART with the I-114 physical model, a level mesh, original
LQR library and momentum observer, inferred-contact feedforward, 5 ms control
and 1 ms physics intervals, 120 ms geometric preparation, 0.6 m/s operating
belt limits and original 0.3 m/s design templates. Record every configuration
and source hash before running. A MuJoCo pilot, if used for runtime estimation,
must receive its own campaign label and must not be merged with Gazebo results.

Choose one supported nominal pose per shell A, shell B, belt A and belt B from
the recorded gain library, away from boundaries. Verify each nominal pose
holds for 10 s with the native controller before a grid is launched. A failed
nominal hold is a result; do not silently substitute another phase. Record
the actual physical contact and shaft phase, not only the intended label.

## Frozen initial-condition grid

First stage: for each of the four support poses, use a 9 by 9 roll/pitch grid
from -8 to +8 degrees in 2 degree steps; all initial velocities are zero.
Use perturbations relative to each verified nominal root orientation:
`R_initial = R_nominal @ Ry(delta_pitch) @ Rx(delta_roll)`; zero perturbation
must exactly reproduce its nominal check. This is 324 requested trials, including the four nominal checks if they use
exactly the same initialization and horizon. Do not count those checks again.

Keep initial root XY and the reference at the nominal target. Set the chosen
orientation and fixed joint phases; determine the lowest nonpenetrating root
height with the same physical collision geometry. Log the height correction
and clearance. Reject an invalid initialization explicitly instead of calling
it a controller fall. Initialize the observer using the production reset
policy; do not provide true contact to the controller. Include its transient.

Second stage, only if the first stage is informative: for shell A and belt A,
use a 9 by 9 roll/roll-rate slice with roll from -8 to +8 degrees and roll rate
from -40 to +40 degrees/s about the perturbed body's x axis; pitch and other
velocities are zero. Transform this angular velocity to the simulator's
declared generalized-velocity frame. These are 162
requested grid positions. Reuse exact overlapping zero-rate trials and report
the resulting unique episode count. With identical initialization, 18 zero-rate
trials overlap, giving 468 unique episodes across both stages. Refine a boundary only as a separately
identified later stage, retaining the coarse grid and every failure.

## Outcome definitions, fixed before trials

Every valid trial runs for 10 s unless the established physical fall detector
fires. Classify each grid point as:

- **Settled:** no fall; throughout the final 2 s, tilt from upright below
  0.5 degrees, XY goal error below 20 mm, XY speed below 20 mm/s, and full
  platform angular speed below 0.05 rad/s. Report each criterion separately.
- **Upright but unsettled:** completes without a fall and fails at least one
  settling criterion. This is not a success point for the recovery map.
- **Fallen:** physical fall detector fires; retain the failure time and cause
  recorded by the detector.
- **Invalid/incomplete:** setup failure, missing samples or process failure;
  exclude from the success denominator and show explicitly on the grid.

Also record settling time (first time all criteria remain satisfied through
the end), peak tilt, peak excursion, time at each actuator limit, physical and
inferred contact transitions, and observer/contact errors. The 10 s horizon
is a finite-time choice: an unsettled trial need not diverge asymptotically.

Plot grid cells without filling untested gaps or drawing a certified boundary.
Title the result **“Empirical recovery map: 10 s, flat ground”**. List the
unplotted coordinates, nominal support, controller and limits in the caption.
This is a two-dimensional slice of a larger state space, not a global ROA.

## Separate experiment for preview's control benefit

Prediction accuracy does not establish a reduction in slip or tracking error.
Use matched native-preview-on/off trials with identical starts, references,
observer, gains and limits on one fixed shell-to-belt and one belt-to-shell
trajectory. Freeze an analysis interval from the reference schedule before
running; align an additional event view to each run's own physical contact
onset because real preparation torques can shift the onset time.

Compare incoming surface slip at load onset, integrated loaded slip, peak
body tilt, spatial tracking error, command changes and final settling. Retain
the full fixed-time comparison so event alignment cannot hide a departure.
The earlier historical MuJoCo handoff result is a useful precedent, but is
not a preview ablation of the current Gazebo Mars campaign.

## What a mathematical ROA claim would additionally require

For a fixed reduced linear model, discrete LQR provides a quadratic function
`V(z) = z.T P z` with a decrease identity. Actuator limits can bound an
unsaturated ellipsoid in that model. For the actual nonlinear controller,
one must also bound the linearization remainder, constant equilibrium
residual, estimation error and the effect of gain/contact switching throughout
the claimed set. Contact consistency and friction/actuator assumptions must
hold there. With free coordinates, define stability relative to an invariant
set rather than claim positive definiteness on the entire 18-state space.

A finite collection of successful trials or sampled negative Lyapunov
differences is evidence, not a proof over the intervening states. The supplied
lectures make this distinction explicit; see [lecture mapping](lecture_mapping.md).
