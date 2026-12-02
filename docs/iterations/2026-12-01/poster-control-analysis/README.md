# I-116 — replace demonstration results with control analysis

**Completed 1 December 2026:** local LQR calculations and descriptive analysis
of existing contact/preview recordings. No controller change or new Gazebo
episode. The nonlinear recovery-map experiment remains proposed.

Open the replacement results column: **[PDF](poster/revision03/poster_results_panel.pdf)**
· **[editable SVG](poster/revision03/poster_results_panel.svg)**
· **[PNG](poster/revision03/poster_results_panel.png)**.
This is a results-only draft matching the original poster's blue visual style;
the supplied raster poster was not an editable source document. Individual
figures and exact analysis sources are linked below.

## Recommended poster story

The current trajectory plot and terrain screenshot demonstrate operation, but
they cannot establish stability, estimator accuracy or the value of preview.
Use three quantitative panels in the results column. Keep one small Mars
image elsewhere for context and use the long video as a demonstration.

| Panel | Completed result | Appropriate claim |
|---|---|---|
| Local feedback stability | 80 retained library operating points; reachable-mode spectral radius 0.99607–0.99644 per 5 ms; Lyapunov identity residual ≤1.29×10⁻¹³ | The reduced, fixed-point LQR design models are stable. Full-state neutral modes and contact switching remain outside this certificate. |
| Contact-estimator accuracy | Equivalent-point RMSE 2.11 mm, p95 4.02 mm; loaded-family agreement 98.81%, falling to 92.84% near support changes | The estimator usually identifies the loaded drive on this recorded Mars route; boundary and low-load errors remain. |
| Geometric preview performance | Detects 122/282 newly loaded patch queries, versus 27/282 for current geometry; false positives 68 versus 22 | Lookahead anticipates some incoming contacts, with a measurable false-alarm tradeoff. This is not a demonstrated tracking benefit. |

The third baseline matters: holding the current inferred load detects 151/282
but produces 233 false positives. Preview precision/recall is 64.21%/43.26%,
compared with 39.32%/53.55% for inferred-load persistence at the 0.05 N
threshold. These are different tradeoffs, not evidence that preview wins every
metric. The supplementary report includes the 1 N sensitivity and all-state
scores; the loaded-state dwell time must not be confused with handoff accuracy.

## Poster text and captions

**Local feedback stability.** “Across 80 retained shell/belt operating points,
the reachable closed-loop eigenvalues lie inside the unit circle. The LQR
quadratic function satisfies the discrete Lyapunov decrease identity. These
are local flat-model results; neutral full-state modes remain, and nonlinear
recovery through contact transitions is not certified.”

Caption: “Largest reduced eigenvalue magnitude versus design shaft phase,
5 ms control period. Dashed line: discrete-time stability boundary. MuJoCo
design model; unchanged I-114 gain library.”

**Contact estimation.** “On one 1,052.6 s Mars simulation, equivalent-contact
point error is 2.11 mm RMS and dominant loaded-family agreement is 98.81%.
Agreement decreases to 92.84% within ±120 ms of physical label changes.
Point position and drive assignment must be assessed separately.”

Caption: “Row-normalized confusion among shell A/B and belt A/B, compared with
saved simulator truth. 210,013 both-loaded samples at 5 ms spacing; total-load
threshold 0.05 N. The separate five-class table includes 507 low-load rows,
all estimated as loaded. Samples are correlated observations of one episode.”

**Contact anticipation.** “Native constant-velocity geometry detects 43.3% of
sampled upcoming load activations versus 9.6% with current geometry held fixed.
False positives rise from 22 to 68. Inferred-load persistence detects 53.5%
with 233 false positives. A matched preview-on/off trial is needed to quantify
its effect on tracking or slip.”

Caption: “Currently physically unloaded families, scored at their own selected
7.5–120 ms horizons. 282 positive queries among 15,669; 5,263 origins at 200 ms
spacing. Future truth is aligned to the nearest 5 ms sample, within 2.5 ms.
TP/FP denote true/false positive queries, not independent physical events.”

## What the lectures add

The [lecture mapping](lecture_mapping.md) identifies exact PDF pages and
connects them to the implementation. Particularly useful are lecture 22,
pp. 7–8 and 11 (Lyapunov/ROA); lecture 24, pp. 16–18 (sampled decrease versus
certified regions); lecture 20, pp. 8–9 (switching); and lecture 17,
pp. 22–23 (disturbance observer dynamics).

In reachable coordinates, the actual discrete LQR design gives

```text
z[k+1] = F z[k],  F = A_c − B_c K_c
V(z) = zᵀ P z
Fᵀ P F − P = −(Q_c + K_cᵀ R K_c).
```

The [controller supplement](controller/README.md) also computes an
actuator-admissible linear ellipsoid and a frozen implemented-feedback branch.
The ellipse is a projection of a reduced linear set, not an observed recovery
boundary. Do not title it “region of attraction of our robot.” A proper
empirical map requires new initial-condition trials; a certified nonlinear
ROA additionally needs nonlinear decrease/invariance and switching arguments.
The [proposed recovery-study protocol](recovery_study_protocol.md) specifies
the grids, initialization, criteria and failure reporting. It has not run.

The observer's default residual-filter pole is `exp(-100×0.005)=0.60653`,
corresponding to a nominal 10 ms time constant. This is an analytical filter
property, not measured end-to-end contact latency: geometry inversion, normal
filtering, model error and state noise matter. The lecture's linear separation
principle cannot automatically certify the nonlinear scheduled architecture.

## Evidence, conditions and verification

- [Controller analysis, matrices, source and checks](controller/README.md):
  exact historical cache/model/source matching, all 80 cached gains reproduced
  bit-for-bit; direct implemented error-map checks at four representative poses.
  There are 80 library points plus one separately computed shaft-row anchor,
  not 80 new nonlinear episodes. Seven historical rejected designs remain visible.
- [Estimator/preview analysis and checks](contact/README.md): all 210,520 raw
  rows for estimator evaluation; uniformly sampled full-movie preview origins,
  excluding the oversampled diagnostic clip and the terminal unheld row.
  Final plotted data and source are in `contact/revision04/`.
- [Lecture source manifest](lecture_manifest.json): 25 PDFs checked against
  the original user archive. Lecture 11 was absent. The archive remains
  reference material, and the PDFs/text remain local rather than duplicated here.
- [Poster source and receipt](poster/revision03/receipt.json): vector exports
  built directly from numeric reports. Earlier layout/source remains under
  `poster/`; revision 02 corrects legend/header/caption spacing and binds the
  final contact report. Revision 03 clarifies dominant-family labels and notation
  after independent visual/scientific review. These revisions change no numerical result.

The local models use MuJoCo 3.16.0, the flat clipped-contact design template,
0.30 m/s belt design limits and original gains. The recorded physical episode
uses Gazebo Harmonic/DART, native N, ideal state measurements, inferred contacts,
0.60 m/s live belt limits, shaft −1 rad, yaw 60.2551 degrees and a fixed 59.1655 m
reference at 0.06 m/s cruise. Simulator truth is read for evaluation only.
Current solver contact and the filtered observer have different time histories;
no delay was fitted to improve the reported score.

Independent numerical reductions reproduce the principal contact statistics
and contingency counts. Algebraic checks verify the controller identity and
input-bound constructions. These checks are not a full repository test suite,
independent simulated trials, hardware validation or an acceptance gate for a
new controller. Original I-114 completion and 7/12 application checks remain
unchanged. No causal explanation of its large departure is claimed.

To rebuild the poster from the tracked compact reports, run from the repository
root into a fresh destination:

```bash
.venv/bin/python scripts/build-poster-control-panel.py \
  --output results/poster_results_panel_reproduction
```

The two analysis READMEs contain reproduction commands and exact raw-input
bindings. New output directories prevent overwriting the evidence. Source
snapshots preserve the executed uncommitted analysis scripts before revision.
