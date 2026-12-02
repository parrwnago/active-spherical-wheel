# I-116: local controller analysis for the poster

**Completed analysis, 1 December 2026. No new Gazebo run and no controller change.**
The 80 retained operating points in the exact I-114 design library have stable
reachable linear dynamics. This is a useful controller result to present, with
the accompanying scope: full-state neutral modes remain, and this calculation
does not establish the nonlinear native controller's region of attraction.

[Poster plot, SVG](local_lqr_stability.svg) · [PDF](local_lqr_stability.pdf) ·
[PNG](local_lqr_stability.png) · [Detailed diagnostics](linear_diagnostics.pdf) ·
[Raw report](report.json) · [Numeric matrices](linear_models.npz) ·
[Independent verification](verification/report.json)

## Suggested poster text

**Local LQR: stable reachable modes.** Across 80 retained flat-model library
operating points covering shell A/B and belt A/B, the reduced closed-loop
spectral radius is **0.99607–0.99644 per 5 ms**. The discrete Lyapunov identity
holds to relative residual **1.29 × 10⁻¹³**. Full models retain **3–4 neutral
modes**. These are local design-model results; nonlinear recovery and contact
switching require separate validation.

Plot caption: “Eigenvalues of each reduced, fixed-operating-point LQR model.
The dashed line is the discrete-time stability boundary. MuJoCo design model;
not a stability certificate for the switched Gazebo controller.”

The historical cache has **87 design attempts, 80 retained operating points,
seven rejections**. Its rejection details remain in the raw report: a growing
discarded mode at the equator and extreme finite-rim shaft gains. Two nearly
equal 0.30 rad entries are historical library entries, so these are not 80
unique phases or 80 nonlinear trials. The analysis also independently designs
the −1 rad shaft-row anchor once. The report's `linearization_count: 80` refers
only to the 80 cached library operating points, not the total number of
finite-difference calls including that additional anchor.

## What was actually computed

The saved I-114 `control_schedule.npz` contains equilibria and gains but no
A/B matrices. The analysis uses the saved equilibrium at each operating point
and the **same model XML, MuJoCo 3.16.0, source hashes, input bounds and 5 ms
interval** to recompute the complete-step central-difference A/B matrices with
epsilon 10⁻⁵. Reconstructed gains agree **bit-for-bit** with all 80 cached gains.
The matched five sources are `control.py`, `model.py`, `sim.py`, `contact.py`,
and `recovery_control.py`; their exact copies are preserved under `source/`.

The template is the flat analytic-clipped-floor MuJoCo model, with nominal
gravity 9.81 m/s², friction coefficient 0.70, torque limits
1.5/0.6/0.6 N m and ideal belt-speed design limits 0.30/0.30 m/s. I-114's
Gazebo Harmonic/DART demonstration uses 0.60 m/s operating belt caps with these
original gains; this calculation intentionally uses the original design bounds.
The model and masses are design assumptions, not measured hardware dynamics.

Let x be the 18-dimensional tangent error, S the diagonal state-scale matrix,
D the diagonal input-bound matrix and T the SVD-derived reachable basis:

```text
x = S T z
A_c = Tᵀ S⁻¹ A S T,   B_c = Tᵀ S⁻¹ B D
z[k+1] = (A_c − B_c K_c) z[k] = F z[k]
V(z) = zᵀ P z
Fᵀ P F − P = −(Q_c + K_cᵀ R K_c)
```

Reachable ranks are 12–13. Every P is positive definite and every reduced F
is strictly Schur stable. Maximum relative Frobenius residual of the identity
is 1.2881 × 10⁻¹³. Maximum numerical reachable-subspace leakage is
1.3962 × 10⁻¹⁰ in scaled coordinates. The largest complete-step equilibrium
offset is 1.0931 × 10⁻¹¹; the identity concerns the homogeneous perturbation
model with that numerical offset omitted. No nonlinear remainder is bounded.
The title “contracts” on the initial plot refers to the P-energy metric, not
necessarily one-step Euclidean-norm contraction.

For each normalized actuator j, define the available equilibrium margin
m_j = 1 − |u*_j|/D_j. The largest quadratic sublevel set of this P that fits
inside all constant actuator bounds has

```text
c_max = min_j m_j² / (K_c[j] P⁻¹ K_c[j]ᵀ)
E = { z : zᵀ P z ≤ c_max }.
```

Under the homogeneous reduced linear feedback, E is invariant and fits the
input box. `linear_diagnostics.pdf` shows its roll/roll-rate **projection** at
four declared representatives: shell A +0.30 rad, shell B −1 rad, belt A π/2,
belt B −1.60 rad. A projection allows other coordinates to vary. It is not a
pure-roll initial-condition section, an empirical recovery map, or a certified
region for the nonlinear/contact-switching system. The roughly ±0.26–0.28 deg
roll projection does not imply that larger initial tilts cannot recover.

## Difference from the native operating controller

The native controller does not apply one unchanged local LQR at every state.
It interpolates gains in phase, blends them by inferred support load, replaces
the shaft row with the initial ordinary-pose row, follows heading, discards
shell material-angle errors, follows measured terrain height and sets shaft
error from `x/R − pitch`. It also has observer states, terrain-dependent lean,
holding and rolling feedforward, preview blending, unloading fade and clipping.
The four physical supports need not remain fixed.

A separate diagnostic freezes those other terms and applies the implemented
feedback error transformation with the I-114 −1 rad anchor shaft row. Its
largest non-neutral eigenvalue modulus is **0.99607–0.99769**, while all
80 points have **five neutral modes**. No eigenvalue exceeds 1.00001.
This is a frozen feedback-branch calculation, not the Jacobian of the complete
observer/controller/plant loop. Neutral modes are counted within 10⁻⁶ of +1;
their semantic interpretation cannot be obtained from eigenvalue counts alone.

`verify-poster-lqr.py` independently checks the energy identity on 50 seeded
directions per operating point, explicitly constructs actuator-boundary
maximizers, and differentiates the actual `_terrain_feedback` method at the
four declared representatives with frozen gains/other branches. Error-map
and command-Jacobian differences are at most 1.12 × 10⁻¹⁶ and
3.56 × 10⁻¹⁵ respectively. The 4,000 directions are algebraic checks on the
same 80 matrices, not independent trials or an additional test suite.

## Reproduction and preserved source

From the repository root, in the existing environment:

```bash
env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python \
  scripts/analyze-poster-lqr.py \
  --output results/poster_lqr_reproduction
env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python \
  scripts/verify-poster-lqr.py \
  --analysis results/poster_lqr_reproduction
```

The analysis refuses to overwrite an existing evidence directory. Its
[registration](registration.json) binds the historical cache and model XML,
current source snapshots and versions before the computations. The preserved
[analysis source](source/scripts/analyze-poster-lqr.py) is the exact source of
these new calculations. The separate
[verification source](verification/verify-poster-lqr.py) is also exact.
`historical_control_schedule.npz` and all matrices needed for algebraic audit
are included; rerunning finite differences additionally requires the bound
model XML and its existing mesh assets. No historical run is overwritten.

There was no failed calculation stage in these scripts. Initial read-only
discovery attempted a nonexistent `configs/` directory before correctly
locating `config/model.yaml`; it did not run a simulator or modify evidence.
