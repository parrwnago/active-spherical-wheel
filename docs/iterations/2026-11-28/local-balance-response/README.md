# I-90 — check local dynamics before redesigning LQR

Status: **completed model screen; STOP_LOCAL_MODEL_INADEQUATE, 14/18 checks pass.**
The existing predictor captures part of the response, but its dynamic errors
exceed the fixed accuracy criteria. The conditional LQR redesign stops at this
gate. Native LQR, momentum observer, feedforward and defaults remain selected.

- [Plain-language findings PDF](evidence/curation/summary_stage01/I90-local-balance-model-findings.pdf)
  · [Prediction plot](evidence/evaluation/completed_stage01/local_prediction.png)
- [Primary report and fixed gates](evidence/evaluation/completed_stage01/report.json)
  · [Detailed interpretation](evidence/evaluation/INTERPRETATION.md)
- [Independent feedback/model audit](evidence/verification/completed_stage01/report.json)
  · [Primary/independent comparison](evidence/curation/comparison_stage01/report.json)
- [Teammate PDF/report/context bundle](../../../../results/local_balance_response_20261128/curation/review_bundle_stage01/I90-local-balance-model.zip)

## What we learned

We adapt the robot's desired lean and holding torque from inferred contact,
but the feedback gains are designed on flat ground. That makes a configuration-
dependent recovery design worth checking. It does not establish a gain problem.
Before designing new gains, we checked whether the existing local model
reproduces the native response around the known disturbance.

The model predicts position and tilt closely over 5 ms, yet its predicted
changes in velocity are substantially less accurate. Each interval starts
again from measured state, so tiny pose errors can hide poor dynamics. The
position error RMS is only 5.74 micrometres and body-up error RMS 0.001100°;
these do not qualify the model for recovery-gain design.

| All 46 intervals | Model error | Allowed error | Result |
| --- | ---: | ---: | --- |
| Linear-velocity increment RMS | 2.056 mm/s | 0.720 mm/s | Fail |
| Linear-velocity increment maximum | 10.460 mm/s | 3.901 mm/s | Fail |
| World-angular-velocity increment RMS | 0.006545 rad/s | 0.003431 rad/s | Fail |
| World-angular-velocity increment maximum | 0.019446 rad/s | 0.014110 rad/s | Fail |
| Body-up direction RMS | 0.001100° | 0.010° | Pass |
| Body-up direction maximum | 0.002971° | 0.050° | Pass |

Actual increment RMS is 3.599 mm/s linear and 0.017155 rad/s angular. The model
errors are 57.1% and 38.2% of those changes, versus the 20% relative RMS
criterion. It does improve over constant velocity/rate by 42.9% and 61.8%,
which passes the separate improvement checks. Preserve that partial utility
alongside all four failed accuracy gates. All eight integrity checks pass;
completion and 14/18 checks are not acceptance.

## Where the mismatch occurs

The largest linear and angular errors occur in the hold 105.520–105.525 s,
which includes a contact-free 1 ms solve ending at 105.525 s. A second
contact-free solve ends at 105.724 s. These samples remain in the primary
comparison. The early-balance window 105.535–105.635 s contains no empty
contact solve, yet its dynamic RMS errors also fail the descriptive criteria:
0.776 versus 0.410 mm/s linear, 0.003519 versus 0.002310 rad/s angular.
The limitation is not confined to one dropout.

All 46 private plane-load fits are bracketed and 45 meet the existing fit
tolerance. At start 105.525 s, inferred load is 16.571 N while the private
model fits 22.594 N, a +6.023 N residual. This occurs AFTER the worst prediction;
it does not explain that preceding error. Calibration is diagnostic, never a
sample exclusion or replacement for the dynamic gates.

This compares private MuJoCo contact response with recorded Gazebo/DART motion.
Local-plane approximation, contact/solver response and changing support can
contribute to mismatch; this test does not isolate one cause. It does not show
the momentum observer is wrong or prove that flat-ground gains cause the
native excursion. No candidate gain set or live-controller improvement follows.

## Fixed setup and measurement boundary

One successful batch makes 46 independent 5 ms predictions starting
105.520–105.745 s and ending through 105.750 s. These are supplied-state,
one-step predictions, not a continuous 0.230 s forecast or a new Gazebo route.
The underlying records are I-89 native N, exactly reproducing I-82 B060: the
original I-76 figure-eight, shaft start −1 rad, yaw 158°, rough-stress Mars
terrain; original 0.30 m/s gain design, 0.60 m/s belt operating limits.

Use the unchanged EstimatedPlanePredictor, private MuJoCo 3.16.0, original
generated model_offroad.xml and installed analytic clipped contacts. The
source mirror has contacts disabled; its private copy enables them. Fit a
plane using current exact simulated q/v and inferred contact point, filtered
normal, load and friction. Calibration uses the previous applied command;
the forecast uses the current emitted applied command. Future terrain,
physical contacts, force truth and endpoint state are evaluation-only. Full
nonzero nominal motion is retained; there is no zero-equilibrium substitution.

Freeze source/rules before predictions, then close the seven prediction
outputs before endpoint scoring. Main registration binds 75 sources and 141
inputs. All anchors remain included. RMS error must be within the larger of
its engineering floor or 20% of actual increment RMS; maximum error within
its floor or 35% of actual maximum. Both groups must be informative and beat
constant velocity/rate by at least 20%. These are prospective engineering
adequacy assumptions, not hardware noise, statistical significance or a
live-loop stability certificate. Failure stops this conditional gain trial.

## Independent checks and setup history

Independent calculation agrees on all 20 compared scalars and ten adequacy
decisions, maximum discrepancy 1.23e−15. Native feedback/error coordinates
and tangent velocity reference reconstruct exactly over all 46 rows;
−K times error matches the recorded LQR term within 2.22e−16. This verifies
bookkeeping, not physical appropriateness of the gains. No bare A−BK stability
claim is made; the live observer, references and gain schedule have dynamics.

Twenty-nine selected contracts pass: nine prediction, twelve evaluation and
eight independent-verification contracts. Earlier source stages overlap and
are not added as extra tests. This is not the full repository suite.

Preserve the failed first execution: it exits 1 before constructing a predictor
because the loader compared float64 precision clocks with float32 compact
clocks. save_run documents that serialization cast; the correction requires
exact equality after casting to the stored dtype and still rejects shifted
rows. Stage02 adds two clock contracts without changing model or criteria.
A pre-registration helper path replacement also briefly pointed at a nonexistent
I-89 stage02 registration; that source/failure is preserved, then the original
I-89 stage01 reference restored before registration. The independent verifier's
strict informative-floor boundary was corrected before data with its original
seven-test stage retained and one additional boundary test. These are setup/
source corrections, not outcome-tuned model or gain retries.

## Reproduction and preservation

Restore archive prerequisites to their original paths and use the recorded
Gazebo/analysis environments. Existing stages refuse overwrite; current-source
reruns must use a fresh namespace and new registration. Historical execution:

```bash
.venv/bin/python results/local_balance_response_20261128/protocol/register.py
.venv/bin/python results/local_balance_response_20261128/protocol/launch.py
.venv/bin/python results/local_balance_response_20261128/protocol/seal.py
.venv/bin/python results/local_balance_response_20261128/evaluation/evaluate.py --predictions results/local_balance_response_20261128/prediction/completed_stage02/predictions.npz --prediction-seal results/local_balance_response_20261128/prediction/outputs_sealed.json --output results/local_balance_response_20261128/evaluation/completed_stage01
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 build/tools/bin/micromamba run -p build/gazebo-env python results/local_balance_response_20261128/verification/verify.py --predictions results/local_balance_response_20261128/prediction/completed_stage02/predictions.npz --root-seal results/local_balance_response_20261128/prediction/outputs_sealed.json --output results/local_balance_response_20261128/verification/completed_stage01
```

There is no new controller-comparison video: no candidate gains or new Gazebo
trajectory were run after the model gate failed. The PDF/plot show the tested
prediction against the actual recorded response. Earlier baseline videos remain
in their original experiment records.

The tracked compact snapshot contains 85 evidence files plus its
[manifest](evidence/manifest.json), including a
[164-member source/diagnostic archive](evidence/source-and-diagnostics.tar.gz)
with both registered source stages and final presentation helpers.

The local [full-evidence archive](../../../../results/local_balance_response_20261128/curation/raw_evidence_stage01/i90_full_evidence.tar.gz)
contains 436 regular members, 60,228,412 bytes; every member's size/hash is
verified. SHA256:
`7a3a2b63a858cff08bedac1168a36269ac33cd9f4fec974a33c14cafd99f7eed`.
It retains exact original-path source/data/model prerequisites and setup stages.
Installed Python/MuJoCo/Gazebo environments are separate. The named review ZIP
contains the compact PDF/report/source evidence, iteration history, teammate
handoff and standalone ChatGPT context revision 25. Preserve folder structure
for links; older-history links require the rest of the repository.
