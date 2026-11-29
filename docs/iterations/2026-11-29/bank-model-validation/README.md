# I-112 — check the existing model before planning a bank transition

Status: completed and independently verified; all four model conditions FAIL
accuracy. The native controller remains selected and unchanged.
The user approved the immediate model check proposed after I111. Native LQR,
momentum observer, contact feedforward and defaults remain unchanged. This
study reuses the two existing I109 native flat/bank recordings; it launches
no Gazebo episode and implements no planner or camera pipeline.

## Design fixed before forecasts

The unchanged EstimatedPlanePredictor receives the measured simulated state
and current inferred plane/load/friction at each start, calibrates under the
previous applied input, and predicts under the actual fine recorded commands.
Those future command values are retrospectively known validation inputs.
Future measured states, contact estimates and physical contacts never reset
the forecast. The fitted plane remains fixed for the whole forecast. Existing
5 ms transition calls reset their own integration/warmstart fields at the
predicted state; this API behavior is preserved and explicitly distinguished
from continuous warmstart and from measured-state correction.

Every 5 ms start from 5.000 through 19.000 s is scored at 5 ms (2,801 per map).
A fixed subset every 50 ms is scored over 0.5 s (281 per map), retaining all
100 fine command holds and predicted nodes. Whole-COM and wheel-center
velocity, world angular velocity and body-up accuracy are evaluated separately
for each map and horizon against constant velocity/rate. Interior forecast
errors, lateral motion, contact changes and load-fit residuals remain visible.
No favorable subset replaces a failed full-window result.

The 5 ms accuracy rules retain I90's 20% RMS/35% peak relative dynamic-error
limits, 20% improvement over no-change velocity/rate, linear floors
0.2/1 mm/s, angular floors 0.002/0.010 rad/s and up limits 0.01/0.05 deg.
At 0.5 s, fixed engineering floors are 2/10 mm/s and 0.020/0.100 rad/s,
with up limits 0.5/2 deg; the same relative/improvement rules apply. These
are study adequacy assumptions, not hardware specifications. Insufficient
excitation cannot yield PASS. Long cross-position 5/15 mm is a separate
descriptive screen and cannot rescue failed dynamic accuracy.

Before outcomes, refine I90's low-excitation reporting: baseline improvement
is not applicable for uninformative groups; RMS/max/up and integrity checks
still apply to all groups. Any such failure is FAIL; otherwise insufficient
excitation is INCONCLUSIVE. This changes status semantics, not accuracy limits.

Primary COM arithmetic and independent model kinematics are kept separate.
All conditions, unsuccessful forecasts and setup errors will be retained.
This is conditional plant-model validation, not a prediction of future LQR
outputs, altered-command response validation or a stability certificate.
No controller/planner change follows automatically from a good replay score.

Working source, fixed design and dense outputs:
`results/bank_model_validation_20261129/`. Results and links will be appended
without replacing this design. Earlier I90 and I109–I111 evidence remains
unchanged. The design is explicitly informed by those prior outcomes; the
new prediction errors were not yet known at the design freeze.

## Completed result — 29 November 2026

The fixed producer completed with actual exit 0 and empty stderr. Both maps
retain all 2,801 short and 281 long forecasts; every node and command hold is
valid, with no excluded starts or computational prediction failures. There
were 5,602 calibrations and 61,240 unique 5 ms holds, totaling 306,200 private
MuJoCo model steps and zero new Gazebo episodes. Long forecasts share their
first node with the corresponding short forecast; these are overlapping views,
not independent physical trials.

| Recorded case / horizon | Root velocity RMS error (mm/s) | Allowed RMS error (mm/s) | COM velocity RMS error (mm/s) | World angular-velocity RMS error (rad/s) | Body-up RMS error (deg) |
|---|---:|---:|---:|---:|---:|
| Flat / 5 ms | 2.004 | 0.434 | 1.111 | 0.008460 | 0.001462 |
| Bank / 5 ms | 1.975 | 0.521 | 1.233 | 0.008217 | 0.001460 |
| Flat / 0.5 s | 161.813 | 5.662 | 188.069 | 2.001292 | 16.556 |
| Bank / 0.5 s | 214.737 | 5.219 | 150.769 | 2.070056 | 16.675 |

Velocity errors are world-vector norms, not lateral departure distances.
The displayed allowed RMS values are the fixed engineering rule evaluated
from each condition's actual motion, not thresholds selected afterward. All
three dynamic groups are informative in every condition. Every condition
fails velocity and angular dynamic-accuracy criteria. The 5 ms body-up errors
pass their limits, but small pose/up errors do not validate velocity changes
or a longer forecast.

At 0.5 s, constant-current-velocity root predictions have RMS errors only
28.310/26.094 mm/s (flat/bank), versus the model's 161.813/214.737 mm/s. The
nonlinear model is therefore approximately 5.72/8.23 times worse on that
metric. Long cross-position RMS error is 13.659/28.415 mm, with maxima
105.640/130.345 mm. Those descriptive position checks cannot rescue dynamic
failure. Interior errors over all 100 fine nodes are retained in the reports.

Initial load calibration completes and brackets at every start. It meets
the existing fit tolerance for 2,769/2,801 flat and 2,726/2,801 bank starts;
all misses remain scored. A good scalar load fit is insufficient to validate
subsequent motion. Predicted versus recorded dominant support families differ
at 32/281 flat and 46/281 bank long endpoints, a descriptive comparison across
different solvers and last-solve pressures, not proof of a unique cause.

All input, current-plane, held-command, state/frame, model-identity and source
integrity checks pass. Independent analytical-versus-MuJoCo kinematics and
reductions agree on 7,365 selected scalar comparisons and 92 shared signal
arrays; maximum discrepancy is 2.84e-14. These are comparison counts, not tests.
All 83 bound sources, 429 inputs, seven receipts and four registrations remain
unchanged. Producer seal SHA
`76ae428ebd1a01da2610acca2796446ffc57ef892a1d94958e248f165376a272`.

## Decision and limits of inference

Stop the proposed use of this predictor for dynamic bank-transition planning
or model-informed gain redesign. Keep native LQR, the momentum observer,
inferred-contact feedforward and existing local geometric drive preparation.
The private EstimatedPlanePredictor is **not** used by that native 120 ms
geometric preview or I111's kinematic C/P reference methods. Its failure does
not itself explain or cause the observed native 29 mm departure or I111's
regression; it identifies an inadequate model for a proposed next method.

Failure on flat ground shows that changing physical terrain is not required
for this forecast mismatch. It does not uniquely separate the estimated-plane
representation, initial calibration, contact/solver differences, warmstart
reset semantics or other model assumptions. The bank also changes geometry
that this fixed-plane model does not receive. No ideal-map model was tested.
No gain redesign, planner implementation, camera addition or outcome tuning
follows this result. Even a good nominal replay would still require validating
response to changed commands before relying on optimization.

The force observer's accurate current-wrench estimate in I110 and this poor
forward prediction are different findings: estimating force from measured
motion does not establish that a separate simulator predicts future contact
forces and motion. The existing baseline's measured performance is unchanged.

## Evidence and setup history

- [Four-page findings PDF](evidence/publication/findings_stage03/I112-bank-model-validation.pdf)
- [Primary report](evidence/evaluation/completed_stage01/report.json)
- [Independent report](evidence/verification/completed_stage01/report.json)
- [Independent comparison](evidence/verification/comparison_stage01/report.json)
- [Producer integrity/coverage review](evidence/prediction/closure_review_stage01/report.json)
- [Reproduction instructions](../REPRODUCE.md)

Final producer 9 focused contracts include the earlier 8 plus one seal-path
guard. Primary 3 and independent 8 have separate scopes; repeated earlier
executions overlap and are not added or described as the full repository
suite. The initial producer receipt's 9-versus-actual-8 count mistake and its
explicit correction are preserved. Producer preflight stage01 exits before
payloads/integration because the old seal path is campaign-relative; stage02
fixes only the namespace while retaining exact hash checks. Both static
controller/Gazebo named robot model comparisons pass.

Publication stage01 has a relative-path CLI binding setup error before report
reads. The same frozen source succeeds with absolute paths in stage02.
Final stage03 is a separately bound, later explanation-only wrapper clarifying
that the private predictor is absent from native/I111 control; it changes no
model, recording, metric or criterion. Earlier source and successful reading
versions are retained. PDF source PNG pages are visually reviewed; structural
PDF checks are distinct from a rasterized-PDF visual review.
QA stage01's later summary used the wrong comparator-count key; its source
and error are preserved, and stage02 corrects that key without changing any
forecast, metric or criterion.

Compact evidence and exact source are tracked here; dense arrays, complete
old input files and the local archive remain separate:
`results/I112-bank-model-validation-full-evidence-20261129.tar.gz`.
A new selected reading bundle is
`results/I112-bank-model-validation-review-20261129.zip`.
Earlier I90/I109/I110/I111 data, criteria and bundles remain unchanged.

[Curation receipt](curation_receipt.json) binds 120 compact files (7,947,539
bytes), a 124-member exact source/metadata archive (486,397 bytes), and the
813-member full local archive (91,895,674 bytes). The latter includes 426
external registered input files totaling 59,502,120 bytes; it does not include
the simulator environment. All 83 frozen sources are archived once, with
earlier failed/tested and later source labeled separately. Identical nested
code snapshots have hash/path cross-references; the full raw archive retains
their original paths. Every archive member was verified, with original files
unchanged. [Validation](validation.json), the external
`reading_bundle_receipt.json` and [packaging source](package_review.py) record
the final selected reading ZIP and document/evidence checks.
