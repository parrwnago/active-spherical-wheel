# I-118 — an explicit local Lyapunov function

[Figure PDF](lyapunov_function.pdf) · [SVG](lyapunov_function.svg) ·
[PNG](lyapunov_function.png) · [Numerical report](report.json) ·
[All numeric arrays](numeric_evidence.npz) · [Ellipse boundary CSV](section_boundary.csv)

This figure uses the actual saved **belt-A LQR design at shaft phase π/2**,
index 34 of I-116. It advances a reduced linear recurrence algebraically, with
no simulator, new finite differences, controller change or Gazebo episode.
The four plotted curves are four deterministic examples from the same local
model, not four new physical trials.

The local design uses scaled reachable coordinates `x = S T z`, where `x`
is the physical 18-component tangent error and `z` has 13 components. With
normalized input deviation `v = D⁻¹(u − u*)`, its cost and feedback are:

```text
J = sum from k=0 to infinity of (z[k]ᵀ Qc z[k] + v[k]ᵀ R v[k])
v[k] = −Kc z[k]
V(z) = zᵀ P z
V(z[k+1]) − V(z[k]) = −z[k]ᵀ (Qc + Kcᵀ R Kc) z[k] < 0, z[k] != 0.
```

`J` adds penalties for error and actuation over time. `V` is the optimal
remaining cost for this fixed unconstrained linear LQR problem. It is a
mathematical score, not measured energy in joules. The weights and state scales
are explicitly preserved in `report.json`; `Qc = Tᵀ Q T`.

The full 13-dimensional ellipsoid `V <= rho`, with **rho = 0.354303169841**, is
invariant under that homogeneous reduced linear feedback and fits the original
constant actuator bounds. Its size comes from maximizing each input over the
whole ellipsoid, including coordinates not shown in the picture. The bound is
set by the shaft input. Original design limits are 1.5 / 0.6 / 0.6 N m and
0.3 / 0.3 m/s; the live nonlinear robot uses larger 0.6 m/s belt limits.

The left panel is a true initial-state **section**, with all other physical
tangent errors initially zero. Both pure roll and pure roll-rate directions
lie in this selected reachable subspace, as verified numerically. In degrees
and degrees/second, respectively, its quadratic is:

```text
V_section(theta, omega)
  = 6.7290305515 theta² + 1.1437407653 theta omega + 0.2240903081 omega².
```

The ellipse crosses zero rate at **±0.229462°** and zero roll at
**±1.257407°/s**. These are conservative local-set intercepts, not maximum
recoverable angles or speeds. The pictured plane need not remain invariant:
the right panel evolves every reduced coordinate and evaluates full `V`.
This differs from a projection, which allows hidden initial errors to vary.

The Riccati identity has relative residual **1.18e−13**. Across the four
recorded 10 s recurrences, every step decreases `V`; the largest scalar
identity error is **1.10e−15**. The sum of stage costs plus terminal `V` agrees
with initial `V` within **1.15e−13**. All computed inputs fit the original bounds.
These algebraic checks supplement the prior matrix identity; they are not a
nonlinear validation campaign or a full repository test suite.

This certificate concerns one fixed homogeneous reduced linear model. A
full-state lift is semidefinite outside the reachable subspace. The complete
native controller changes/blends gains, estimates contacts, previews and clips
inputs; no common Lyapunov function or bound on nonlinear/model errors is
proved here. Do not call the shaded ellipse a certified nonlinear Gazebo ROA.
The measured I-117 recovery map answers a separate empirical question.

## Reproduction and revisions

From the repository root, using a fresh output path:

```bash
.venv/bin/python scripts/plot-lyapunov-roa.py \
  --output results/lyapunov_figure_reproduction
```

[Input/source registration](registered_before_analysis.json),
[exact executed source](executed_plot-lyapunov-roa.py), and
[generated artifact inventory](artifact_manifest.json) bind this analysis.
This README and [revision receipt](revision_receipt.json) are later reading
notes outside that original generated inventory. Stage 01 remains preserved:
its captions overlapped the x-axis labels and its inactive input row emitted
a divide-by-zero warning. Stage 02 fixes layout, explicitly uses an infinite
constraint level for zero-gain rows, and adds the nonzero-state condition to
the strict-decrease equation. All listed numeric results are exactly unchanged.
