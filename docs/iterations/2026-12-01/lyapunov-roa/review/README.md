# I-118 independent mathematical review

The [executed review](executed_review.py) reads the saved I-116 matrices and
design cache. The [report](report.json) passes the algebraic checks below.
It invokes no simulator and adds no physical recovery trials.

The final figure also passes a separate [stored-data audit](figure_audit.json)
using [this exact source](audit_figure.py): physical initial-plane reconstruction,
all four full-state recurrences, contour boundary, value/cost reductions and
eight output-file hashes agree. The final stage-02 figure is legible; the
stage-01 caption overlap remains preserved as an earlier presentation attempt.

## We have both a cost function and local Lyapunov functions

For a fixed design point, the LQR chooses normalized input changes `v` to
minimize

```text
J = sum from k=0 to infinity of (z[k]' Qc z[k] + v[k]' R v[k]).
```

`z` contains the scaled, reachable state errors; `Qc = T' Q T` and `R` are the
actual design weights. The coordinate map is `x = S T z`, where `x` is the
18-dimensional physical tangent error. Input changes are `delta_u = D v`.
For that unconstrained homogeneous linear model, its optimal remaining cost is
`V(z) = z' P z`. Under `v = -Kc z`,

```text
V(z[k+1]) - V(z[k]) = -z[k]' (Qc + Kc' R Kc) z[k].
```

This makes `V` a Lyapunov function for that reduced linear model. It is a
weighted error/effort score, not mechanical energy. There are different `P`
matrices at the retained operating points; no common function for the full
contact-switching native controller has been established. In particular, the
native controller changes the feedback error map and shaft gain row and adds
observer, preview and other state-dependent terms.

## Why the mathematical picture uses belt A

An initial drawing candidate used shell A at shaft +0.30 rad. Pure roll and
roll-rate coordinate directions do not lie in its reachable subspace: their
unit-vector projection residuals are 0.09575 and 0.03065. A projected ellipse
therefore cannot be described as a section with every other error equal to zero.
That candidate is rejected for this particular figure; the historical I-116
projection remains valid when labeled as a projection.

At **belt A, shaft pi/2, saved index 34**, both directions lie in the reachable
subspace to numerical residuals 4.03e-14 and 1.13e-14. This permits a true
initial-state section: all physical errors except roll and roll rate are zero.
Using degrees and degrees/second, the restriction of the actual `V` is

```text
V(theta, omega) = 6.7290305515 theta^2
                + 1.1437407653 theta omega
                + 0.2240903081 omega^2.
```

The selected `P` is 13-by-13 and positive definite (smallest eigenvalue
0.0622131); the Lyapunov identity has relative residual 1.18e-13. A declared
2,000-step reduced matrix recurrence verifies `initial V = accumulated cost +
terminal V` to 2.71e-14. This is an algebraic check on an existing model, not
2,000 independent tests or a Gazebo rollout.

## What the ellipse establishes

The full 13-dimensional set `V <= 0.354303169841` lies inside the original
actuator box and is invariant under this fixed homogeneous linear feedback.
The bound uses 1.5/0.6/0.6 N m and 0.3/0.3 m/s, matching the original gain
design. The live Gazebo controller uses 0.6 m/s belts. The shaft command is
the limiting row for this conservative full-set bound.

Its pure-roll/rate section crosses zero roll rate at +/-0.229462 degrees,
and zero roll angle at +/-1.257407 degrees/s. These are **section intercepts,
not maximum recoverable disturbances**. The section itself need not remain
invariant: a trajectory can develop other state errors while remaining inside
the full reduced ellipsoid. An unconstrained stable linear model attracts its
entire reduced state space; the displayed ellipse is a conservative subset
that also respects the input box.

Lifting the reduced quadratic to all 18 state coordinates produces a
semidefinite form, not a positive-definite full-state certificate. The ellipse
does not certify the nonlinear Gazebo system, switching, uncertain sensing or
all initial estimator states. I-117's sampled 10-second body/task recovery maps
are separate evidence; they can show much larger successful starts without
contradicting this conservative local construction.

## Preserved review corrections

The first review attempt divided by the zero support of an inactive actuator
row, causing a warning, and failed a saved-versus-recomputed scalar comparison.
The initial diagnosis incorrectly attributed the comparison failure to that
division; its [original receipt](failed_review_stage01_superseded_diagnosis.json)
is retained. The [corrected receipt](failed_review_stage01.json) identifies
the actual 1.2379e-14 roundoff difference against an overly tight 1e-14 tolerance.

After explicitly treating zero-gain rows as imposing no finite bound, the
[second attempt](failed_review_stage02.json) still failed that same tolerance.
The final review uses 1e-12 for this comparison. Exact sources of both failed
attempts are preserved. No physical result or scientific acceptance gate changed.

The parent I-118 record contains the resulting figures and iteration decision.
