# I-119 — recommended poster results

Lead with the complete controller's measured recovery. Give contact estimation
and preview their own smaller result panels. Put the LQR cost and local
Lyapunov equations in a compact Methods/theory box. The ellipse remains useful
supporting material, but its fixed-model, two-coordinate interpretation makes
it a less direct headline for the robot than the recovery experiment.

[Recommended Results column — PDF](poster/stage03/poster_results_column.pdf) ·
[Editable SVG](poster/stage03/poster_results_column.svg) ·
[Compact Methods/theory box](poster/stage03/methods_theory_box.pdf)

## Recommended visual order

| Space | Question | Figure and message |
| --- | --- | --- |
| About half of Results | Which tested disturbances recover? | A shell-A roll/pitch recovery map, compact counts for all four initial supports, and one recovered/unsettled trajectory pair. Initial support and lean direction affect the outcome. |
| About one quarter | Does the estimator identify the support? | Contact-point error plus overall and near-transition dominant-support agreement. Handoffs are more difficult than long steady-contact intervals. |
| About one quarter | Does preview anticipate contact? | All three predictor baselines, showing detections and false alarms together. Looking ahead improves on current geometry, with a measurable tradeoff. |

Keep one small terrain image or video link as context. The quantitative figures
should occupy the main Results area. A fully green rate map is useful evidence
but takes more poster space than its message requires; state its tested range
and retain the complete map in supplementary material.

## Result 1: recovery and transient behavior

Suggested claim: **Recovery depends on initial support and lean direction.**

The tilt sweep contains 324 initial states. Of 321 valid 10 s histories, 299
meet all body/position settling criteria and 22 remain upright but unsettled.
Three native simulator startup failures remain explicitly marked. Initial
support counts are shell A 58/80, shell B 80/80, belt A 80/80 and belt B 81/81.
These are observed results on a specified deterministic grid, not estimates of
the robot's probability of success under arbitrary disturbances.

Use the existing posthoc pair to explain the difference between surviving and
recovering: shell A at roll -4° / pitch -2° recovers, while roll -2° / pitch -4°
retains about 1.17° of tilt and 26.3 mm position error. Their initial total lean
is approximately equal. The pair illustrates the measured outcome; it does
not identify a unique causal mechanism.

An additional useful metric is **how quickly successful starts settle**.
Among the 299 successful tilt trials, the median is **2.15 s**, the 95th
percentile **3.23 s**, and the maximum **7.36 s**. Keep the 22 unsettled and
three invalid cases visible; these timing statistics are conditioned on success. Settling means the
first recorded time after which all four criteria remain satisfied through the
end of the 10 s recording; it is not simply the first threshold crossing.

The [supplemental metric report](supplemental_metrics/README.md) also shows
that 20 of the 22 unsettled histories never reach an applied actuator limit.
This does not identify the failure mechanism, but it prevents attributing all
unsuccessful recoveries to saturation. Keep this in supporting material.

The separate roll/rate slice passes at every sampled point within roll ±8° and
roll rate ±40°/s at zero pitch, for shell A and belt A. Its 162 plotted positions
include 18 episodes shared with the tilt view, so it contributes 144 new
episodes. It does not locate an outer recovery boundary.

Caption essentials: flat plane, gravity 9.81 m/s², requested initial velocities
zero for the tilt map, other physical states at the declared nominal support
pose, and the fixed final-two-second limits. Call this **Measured 10-second
recovery**, not a complete or certified nonlinear ROA. Internal wheel motion
and heading are not required to return to their original values.

## Result 2: contact estimation, especially handoffs

Suggested claim: **Support estimation is accurate during most of the route,
with larger errors near contact changes.**

- Equivalent-contact-point RMS error: 2.11 mm; 95th percentile: 4.02 mm.
- Support-label agreement over all recorded samples: 98.57%.
- Agreement within ±120 ms of a physical support-label change: 92.84%.
- The earlier both-loaded-only dominant-family agreement remains 98.81%.
- Within those transition windows, the both-loaded point RMS error is 3.54 mm.

For the poster comparison, use **98.57% overall versus 92.84% near transitions**: both include the no-support label. The overall population is all 210,520 rows; the transition subset contains 42,035 rows. The separate 98.81% figure uses 210,013 both-loaded rows, as do the point-error statistics. This changes the presentation denominator, not any recorded result. A high overall average is not a complete measure of handoff quality.
The observer also misses all 507 saved total-load gaps at the 0.05 N threshold.
Those are solver-load gaps, not established airborne episodes. Retain this
limitation in the supporting report rather than claiming reliable no-contact
detection.

These results use ideal simulator motion measurements from one recorded
1,052.595 s Mars-terrain episode, not noisy hardware measurements. Same-time
solver contact and filtered inferred contact are different temporal operators;
no fitted lag correction was used.

## Result 3: preview tradeoff

Suggested claim: **Geometric preview catches more upcoming activations than
holding the current geometry, while producing more false alarms.**

| Prediction | Detected / 282 future activations | Recall | False alarms |
| --- | ---: | ---: | ---: |
| Hold current geometry | 27 | 9.57% | 22 |
| Preview geometry | 122 | 43.26% | 68 |
| Hold current inferred load | 151 | 53.55% | 233 |

Include the third baseline. Omitting it would hide an informative tradeoff:
preview is more selective, but does not detect the most activations. These are
15,669 eligible currently-unloaded patch queries from one recorded episode,
with each patch's native 7.5–120 ms horizon. They are correlated samples, not
282 independent trials or a measured improvement in vehicle tracking.

Preview predicts geometry, not a calibrated probability or future contact
force. The original Mars demonstration completed its route with 7/12
application checks passing; this analysis does not change that outcome.

## Supporting theory

Methods can show the actual design objective and value function:

```text
J = sum_k (z_k' Qc z_k + v_k' R v_k),
V(z) = z' P z,
V_next - V = -z' (Qc + Kc' R Kc) z.
```

Here `z` is the scaled reachable error and `v` is normalized input deviation.
The 80 retained fixed reduced LQR designs have positive-definite `P` and
decreasing `V`. This establishes local design-model behavior. It does not
cover the full native loop with changing contact, estimator state, gain
blending, preview and clipping. Keep the genuine belt-A ellipse and its
four linear value-decay curves as supplementary detail or a small inset.

## The most valuable missing experiment

The next strong control result would be a **matched preview-on/off comparison**
with the same route, initialization, controller settings and disturbances.
Report balance/tracking error, contact slip or contact-tangent speed mismatch,
actuator-command peaks and completion/fall outcomes. This would test whether
the forecast actually improves control, which forecast accuracy alone cannot
establish. The experiment remains proposed; no new physical episode is run
for this presentation task.

After that, a declared sensor-noise/model-uncertainty sweep would test robustness
beyond the ideal state and assumed physical parameters. Do not describe it as
completed evidence. More ellipse slices alone would add less evidence about
the integrated controller than these comparisons.

## Evidence and reproducibility

This presentation reuses [I-116 contact/preview analysis](../poster-control-analysis/contact/README.md),
[I-117 recovery records](../recovery-region/README.md), and
[I-118 local Lyapunov analysis](../lyapunov-roa/README.md). Supplemental metrics
are descriptive reductions of those saved records. No controller, estimator,
plant, limits or acceptance gates change, and no new physics is run.

Exact rendering and reduction sources, input/output hashes, compact point
tables and preserved revisions accompany the new artifacts. Current figures
are a presentation revision, not replacements for earlier experimental results.


The [displayed-value receipt](poster/stage03/displayed_values.json) lists every
headline metric and the source reports and raw example trajectories. The
[render registration](poster/stage03/registered_before_rendering.json) and
[artifact manifest](poster/stage03/artifact_manifest.json) preserve the exact
renderer and outputs. The original I-116 poster remains unchanged. Stage01
used the earlier loaded-only overall estimate; stage02 uses the all-row label
comparison and adjusts spacing. Stage03 explicitly fixes other initial physical
states and names the preview comparison baseline. No recorded value changes.

To render a new separately named copy from the repository root:

```bash
.venv/bin/python scripts/build-poster-results-synthesis.py \
  --output results/poster_results_synthesis_reproduction
```

The example trajectories are the same posthoc selected I-117 pair, not new
physical runs or a separate validation set. Large raw recordings stay at their
bound local paths; this folder retains compact reports and publication assets.


The [final delivery verification](delivery_verification.json) checks the
independently reduced displayed values, input/output hashes, exact source,
local links and both PDF exports. Its [executed source](verify_delivery.py)
uses the existing NumPy environment and temporary `pypdf` installation.
[Setup corrections](delivery_setup_correction.json) retain the initial optional
dependency and overly strict text-length check failures. No scientific result
or acceptance criterion changed during those delivery checks.
