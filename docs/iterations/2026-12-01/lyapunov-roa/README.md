# I-118 — the Lyapunov function, LQR cost and recovery diagram

We have **a quadratic Lyapunov function for each local LQR design**. We do not
yet have one function proved to decrease for the complete nonlinear controller
through contact switches, observer transients and command clipping. The two
diagrams below deliberately describe different parts of the evidence.

[Both figures in one PDF](lyapunov_and_recovery.pdf) ·
[Local Lyapunov figure](local_lyapunov_stage02/lyapunov_function.pdf) ·
[Measured recovery diagram](empirical_diagram/stage02/empirical_recovery_region.pdf)

## What the three terms mean

| Term | Plain meaning | What we have |
| --- | --- | --- |
| Cost function | The score the controller is designed to minimize: balance/tracking error and actuator commands accumulated over time. | The actual quadratic LQR design objective. |
| Lyapunov function | A positive score that decreases as a specified system approaches its target. | A positive quadratic value function for each fixed reduced linear LQR model. |
| Region of attraction | Starting states from which the system eventually approaches its target. | A verified invariant sublevel set for the local linear model, plus sampled 10 s body/task recovery maps for the nonlinear simulated controller. A complete nonlinear ROA remains unproved. |

A cost chosen by a designer does not automatically decrease during motion.
Here the Riccati solution connects the LQR cost to a valid local Lyapunov
function. The value is a weighted score, not distance in metres or physical
energy in joules.

## The actual functions

Let `z` denote the scaled reachable error coordinates used in the saved LQR
design, and `v` the actuator-command deviation normalized by the design limits.
The reduced local model is `z[k+1] = Ac z[k] + Bc v[k]`. The objective is

```text
J = sum from k=0 to infinity of (z[k]' Qc z[k] + v[k]' R v[k]).
```

`Qc` penalizes state error; `R` penalizes actuator commands. The five commands
are shaft/shell torques and ideal belt surface speeds. The design uses the
state scales and weights recorded in the original controller; it does not
assign equal physical meaning to one radian, one metre and one metre/second.

The Riccati matrix `P` gives both the optimal remaining local LQR cost and a
Lyapunov function:

```text
V(z) = z' P z,                  v = -Kc z,
V(z[k+1]) - V(z[k]) = -z[k]' (Qc + Kc' R Kc) z[k] < 0  for z[k] != 0.
```

These are discrete-time equations with a 5 ms step. All 80 retained designs
have positive-definite reduced `P` matrices and satisfy this identity to the
saved numerical precision. There are 12–13 reachable coordinates. Lifting the
quadratic to the full 18-dimensional tangent state leaves unpenalized
directions, so it does not prove convergence of every full-state coordinate.
Each local design has its own `P`; this is not a demonstrated common function
for arbitrary switching between designs.

## What the ellipse means

For a fixed local model, `V <= rho` is an ellipsoid. Choosing a sufficiently
small `rho` keeps every predicted command inside the original design limits.
Because `V` decreases, the full reduced-linear trajectory stays in that
ellipsoid and approaches zero. The plotted ellipse is a two-dimensional
**section of that full set**, with all other initial error coordinates zero.
The trajectory can subsequently leave the two-dimensional plane while staying
inside the full ellipsoid.

The representative is belt A at shaft phase pi/2, saved design index 34.
Its pure physical roll and roll-rate directions lie in the reachable
subspace, allowing a genuine section. For roll `theta` in degrees and roll
rate `omega` in degrees/second, the section is approximately

```text
V(theta, omega) = 6.72903 theta^2 + 1.14374 theta omega + 0.224090 omega^2.
rho = 0.35430317.
```

The zero-rate intercept is about +/-0.22946 degrees; the zero-roll intercept
is about +/-1.25741 degrees/second. These are conservative section intercepts
of one input-admissible quadratic sublevel set. They are **not maximum
recoverable angles or speeds**. The unconstrained stable linear model itself
has an unbounded attraction region; the displayed level additionally enforces
the input box using this particular `P`.

The original design limits are 1.5/0.6/0.6 N m and 0.3/0.3 m/s. The nonlinear
native controller uses modified errors, gain scheduling/blending, observer
states, preview and 0.6 m/s live belt caps. We cannot transfer this local-model
ellipse directly to that complete controller or to rough terrain.

The shell-A roll/rate plane fails the same reachable-subspace check. Its
earlier ellipse was correctly labeled a **projection**, allowing other state
coordinates to vary. Relabeling it as an all-other-states-zero section was
considered and rejected; that distinction is retained in the review.

## What the recovery diagram means

The companion diagram shows the actual I-117 Gazebo/DART starts: roll/pitch
from -8 to +8 degrees, requested initial velocities zero, four initial support
poses, flat ground and gravity 9.81 m/s². Each point is a recorded experiment.

- Green: the body and position meet every settling criterion in the final
  two seconds of the 10 s run.
- Orange: the robot stays upright but misses at least one settling criterion.
- Black cross: simulator startup failed; no physical recovery conclusion.

There are 299 recovered, 22 upright but unsettled and three invalid starts
in this 324-position tilt view. The separate I-117 rate view and overlapping
zero-rate points are not added as extra trials here. No boundary is drawn
between samples. An orange point is not a proof that eventual recovery is
impossible. Heading and internal wheel motion are not required to return to
their initial values.

The local ellipse uses roll/rate axes and a linear design model. The empirical
figure uses roll/pitch axes and the complete simulated controller. Overlaying
the two would give a misleading comparison.

## Suggested poster wording

Methods: "Local LQR minimizes weighted state error and normalized actuator
commands. Its Riccati matrix defines V(z) = z' P z."

Results: "The local reduced-linear design has a decreasing quadratic
Lyapunov function and an input-admissible invariant sublevel set. Separate
nonlinear simulations map finite-time recovery: 299/321 valid tilt starts
settle; 22 remain upright but unsettled. Three simulator startup failures are
marked separately."

Use **Local Lyapunov analysis** and **Measured 10-second recovery map** as the
two plot titles. A cost contour alone would not establish nonlinear stability.

## Provenance

This is new algebraic analysis and presentation of preserved I-116 matrices
and I-117 outcomes. It changes no controller, estimator, plant configuration
or acceptance criterion and adds no physical simulation episodes.

The source analyses are [I-116 local LQR](../poster-control-analysis/controller/README.md)
and [I-117 recovery](../recovery-region/README.md). The supplied lectures'
relevant sections are listed in the [lecture mapping](../poster-control-analysis/lecture_mapping.md),
especially lectures 22–24 on Lyapunov sublevels and the difference between
sampled evidence and a certificate covering a whole region.


The [independent mathematical review](review/README.md) and
[final stored-data audit](review/figure_audit.json) verify the true section,
positive-definite matrices, Lyapunov/cost identities, full reduced-model
recurrences and artifact bindings. The
[local plot report](local_lyapunov_stage02/report.json) preserves the numerical
coefficients, contours and four illustrative recurrences; the
[empirical plot report](empirical_diagram/stage02/report.json) preserves every
selected initial condition and its original I-117 outcome. Early render and
review corrections remain in their own stage directories.

Reproduce the diagrams from the repository root into fresh directories:

```bash
.venv/bin/python scripts/plot-lyapunov-roa.py \
  --output results/lyapunov_diagram_reproduction

.venv/bin/python docs/iterations/2026-12-01/lyapunov-roa/empirical_diagram/build_empirical_diagram.py \
  --output results/empirical_diagram_reproduction
```

These commands read saved evidence and perform algebra/rendering; they do not
advance a physical simulator. The [delivery manifest](delivery_manifest.json)
binds the two reviewed vector PDFs and the source used to concatenate them.
