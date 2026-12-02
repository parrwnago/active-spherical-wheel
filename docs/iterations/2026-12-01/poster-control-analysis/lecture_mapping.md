# Lecture references for the poster analysis — 1 December 2026

The supplied `Lectures_export.zip` contains 25 PDFs (lectures 1–10, 12–25,
and the stochastic/robust-control presentation). Lecture 11 is absent.
The PDFs were treated as reference material, not task instructions. The
[manifest](lecture_manifest.json) records the archive and individual PDF hashes.
PDFs and extracted text remain local under
`results/poster_control_analysis_20261201/lectures/`; page numbers below are
one-based PDF pages, which can differ from printed slide numbers after overlays.

The strongest poster story is three quantitative questions: which local
controller modes are stabilizing, how reliably the observer identifies the
loaded drive, and whether preview predicts upcoming support better than a
simple persistence baseline. A terrain movie supplies context for these tests.

| Poster question | Specific lecture reference | Appropriate analysis and limit |
|---|---|---|
| What does the LQR actually stabilize? | Lecture 4, pp. 13–14; lecture 5, p. 14; lecture 2, pp. 15–18 | Linearize about a verified equilibrium and report closed-loop poles. Translate continuous-time slide conditions into the implementation's discrete-time condition `abs(lambda) < 1`. Small poles alone do not determine nonlinear recovery extent. |
| How large is the recovery region? | Lecture 22, pp. 7–8 and 11; lecture 23, pp. 19 and 25 | Start with the LQR quadratic candidate and verify decrease, feasibility and invariance on a declared domain. A tilt/rate sweep is an empirical finite-time recovery map unless a domain-wide certificate is supplied. |
| Can samples establish a formal ROA? | Lecture 24, pp. 16–18 | Sampled negative Lyapunov increments are useful diagnostics. Certification between samples needs an additional bound, such as the lecture's Lipschitz covering argument. Plotting an ellipse over passing trials is insufficient. |
| Do stable shell/belt modes imply stable handoff? | Lecture 20, pp. 8–9; lecture 18, p. 3 | Separate within-mode dynamics from switching. A common Lyapunov function, or mode-specific functions satisfying transition inequalities, is needed for a corresponding hybrid certificate. Isolated local gains do not establish that certificate. |
| How quickly should the momentum observer respond? | Lecture 17, pp. 22–23 | Analyze disturbance-estimate error dynamics and report measured wrench error and lag. Higher bandwidth tracks changes faster but increases sensitivity to noisy state/model residuals. |
| Why can contact estimation still fail with a good wrench estimate? | Lecture 25, pp. 5–6 and 23 | Separate continuous wrench estimation from nonlinear contact reconstruction and discrete patch assignment. The linear separation principle does not automatically apply to this hybrid controller/estimator. |
| What makes preview useful? | Lecture 17, pp. 4 and 28; lecture 25, pp. 7–8 | Validate predictions over the horizon actually used, compare against a declared baseline, and distinguish prediction error from closed-loop benefit. Native geometric preparation is not a probabilistic Kalman estimate. |
| Can we claim robustness? | Stochastic/robust-control presentation, pp. 13–15 and 27–28 | A declared finite disturbance/parameter sweep supports sensitivity claims over that tested set. Worst-case stability or an induced-gain bound requires the corresponding assumptions and certificate. |

## Implementation-specific interpretation

The controller is discrete-time. For a fixed local model
`e[k+1] = A e[k] + B delta_u[k]`, with `delta_u = -K e`, write
`Acl = A - B K`. If `P` is a positive-definite Riccati solution in the same
coordinates, then the LQR identity is

```text
V(e) = e' P e
V(Acl e) - V(e) = -e' (Q + K' R K) e.
```

This establishes decay for that unconstrained linear model under the necessary
stabilizability/detectability assumptions. The repository's
[design_lqr](../../../../src/spherical_wheel/control.py) scales states and inputs
and solves the Riccati equation on a numerically reachable subspace. A matrix
lifted from that subspace can be semidefinite on the full state. Report retained
dimension, discarded modes and coordinate scales before interpreting its level
sets. Free heading and internal cyclic directions also mean task recovery need
not mean convergence to one full-state equilibrium.

The [gain library](../../../../src/spherical_wheel/recovery_control.py) checks
equilibrium residuals and permits a full spectral radius up to `1.0001`.
`design_lqr` permits discarded-mode magnitudes up to `1.00001`. These are
numerical acceptance tolerances, not proofs of strict contraction. Use the
actual poles and residuals in the analysis; do not convert a cache acceptance
flag into a strict stability claim.

For a genuinely positive-definite `P`, the linear model's unsaturated region
can be bounded using each physical-input row `k_i` and the available symmetric
margin `m_i` around equilibrium:

```text
rho_input = min_i m_i^2 / (k_i P^(-1) k_i').
```

This formula follows by maximizing `abs(k_i e)` on `e' P e <= rho`.
It applies only in matching state/input coordinates, for rows with nonzero
denominator and nonnegative margins. It is an input-feasibility bound; contact
mode boundaries, nonlinear Lyapunov decrease, model mismatch and switching
still need separate checks before calling the set a nonlinear ROA estimate.

The [momentum observer](../../../../src/spherical_wheel/contact_sensing.py)
uses measured generalized position/velocity, prior applied torque and a dynamics
model to infer interval-mean external generalized force. Its low-pass step is
exact for an interval-held input:

```text
r[k] = a r[k-1] + (1-a) f_interval[k],  a = exp(-omega_c * dt).
```

At the default `omega_c = 100 rad/s` and `dt = 0.005 s`, `a = 0.606531`
and the nominal continuous-time filter time constant is `10 ms`. This is a
filter property, not a measured end-to-end contact-estimator settling time.
Momentum integration error, state noise, external pushes, contact geometry,
and the downstream normal filters remain relevant. The ordinary normal filter
uses `40 ms`, while rim handling can use `400 ms`; load filtering uses `20 ms`.
Campaign metadata must verify which settings were active.

`SupportLocator` maps the resultant force/moment to an equivalent sphere support
and then to shell, belt or rim bands. That inversion uses geometric assumptions;
a net wrench does not generally identify every contact in a multi-contact
distribution. Therefore report at least equivalent-point error **and** loaded
patch classification/load-share error. A small point error can cross a patch
boundary and assign the wrong drive. A confusion matrix is especially useful
here because the error directly affects gain blending and rolling commands.

## Proposed experiments that require new evidence

These protocols are proposals, not completed runs in this mapping document.

1. **Empirical recovery slices:** on a fixed flat Gazebo/DART plant, perturb
   platform tilt and tilt rate on a declared grid; repeat representative
   shell/belt/rim shaft phases. Keep heading, reference, observer initialization,
   limits and all remaining state coordinates fixed. Define success before
   running: no fall or invalid simulation and a final sustained window inside
   position, attitude, translational-speed and angular-speed tolerances. Report
   every tested point, saturation and recovery time. Label the figure a
   finite-time, two-dimensional slice; it is not the full 18-state ROA.
2. **Estimator quality:** compare aligned saved observer output against the
   preceding physical interval wrench for model-residual accuracy, and also
   against the explicitly identified current-time contact truth for operational
   latency. Report point/load errors, a patch confusion matrix and transition
   delay. Separate dominant-patch labels from multi-patch truth and declare
   load thresholds, ties and exclusion counts. Do not silently shift timestamps
   to minimize error.
3. **Preview quality:** score native candidates at each candidate's actual
   selected future time (up to 120 ms), or implement a separately labeled fixed
   horizon study. Compare against persistence using the same origins, targets
   and patch/exposure definition. Report precision/recall and lead time for
   support events. Native preparation weights are command blending weights,
   not probabilities. Predicted exposure is also different from future
   physically loaded contact; score each target separately.
4. **Preview control benefit:** only matched closed-loop runs with preview
   enabled/disabled can attribute changes in path, balance or command jumps to
   preview. Saved-trajectory forecast accuracy alone does not show that the
   controller benefits from the forecast.

The current controller, observer and preview should stay unchanged while these
diagnostics are developed. Existing recording reuse needs no new physical run;
claims of recovery extent or intervention benefit need the corresponding
prospectively specified simulations.
