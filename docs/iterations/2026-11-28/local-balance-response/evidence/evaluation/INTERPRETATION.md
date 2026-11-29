# I-90 — the local model does not pass the recovery-design screen

Status: **completed prediction assessment; STOP_LOCAL_MODEL_INADEQUATE**.
All 46 predictions are finite and successful, all eight integrity checks pass,
and no sample is excluded. Four dynamic-error gates fail: linear-velocity
increment RMS/maximum and WORLD-angular-velocity increment RMS/maximum.
Fourteen of 18 combined integrity/adequacy checks pass. This is not an accepted
controller improvement and no gain redesign follows under this model.

## Plain-language finding

The model captures part of the motion, and performs better than predicting no
velocity change. But it substantially underpredicts the change in motion during
the tested disturbance. Its small position and body-up errors do not establish
good recovery dynamics: each five-millisecond prediction starts again from the
exact recorded state. Velocity-change errors expose the short-horizon mismatch
that a nearly correct pose can hide.

| Primary, all 46 holds | Actual increment RMS | Prediction-error RMS | Allowed RMS | Prediction-error max | Allowed max |
| --- | ---: | ---: | ---: | ---: | ---: |
| World linear velocity | 3.59861 mm/s | 2.05645 mm/s | 0.71972 mm/s | 10.45993 mm/s | 3.90119 mm/s |
| WORLD angular velocity | 0.0171555 rad/s | 0.00654535 rad/s | 0.00343109 rad/s | 0.01944554 rad/s | 0.01411006 rad/s |

The RMS errors are 57.15% of actual linear-velocity increment RMS and 38.15%
of actual angular-velocity increment RMS, versus the registered 20% relative
RMS allowance. Both beat the constant-current-velocity/rate baseline by more
than the required 20%; that partial benefit does not override the failed
accuracy limits. Predicted-versus-actual body-up error passes: RMS 0.00110046°,
maximum 0.00297096°, versus allowed 0.01°/0.05°.

## Fixed windows and contact timing

| Registered command-start window | Holds | Linear error RMS/max, mm/s | WORLD angular error RMS/max, rad/s |
| --- | ---: | ---: | ---: |
| Initial kick [105.520,105.535) s | 3 | 6.24375 / 10.45993 | 0.0118811 / 0.0194455 |
| Early balance [105.535,105.635) s | 20 | 0.77637 / 1.19613 | 0.00351876 / 0.00540028 |
| Late balance [105.635,105.750) s | 23 | 1.68787 / 2.30268 | 0.00751693 / 0.01003518 |

The largest linear and angular errors both occur over the command hold
105.520→105.525 s. The original 1 ms recordings contain an empty-contact solve
ending at 105.525 s, and another ending at 105.724 s inside the
105.720→105.725 s hold. These are retained in all primary metrics.

The failure is not confined to those contact-free instants. The registered
early-balance window contains no empty-contact solve, yet its RMS errors also
exceed its descriptive window limits: 0.776 versus 0.410 mm/s linear and
0.003519 versus 0.002310 rad/s angular. These windows explain where error occurs;
no subset replaces the failed all-anchor primary screen.

## Calibration and integrity

All 46 private load fits report a bracket; 45 satisfy the existing calibration
tolerance. The one miss is at command start 105.525 s: estimated load
16.57092 N versus private calibrated load 22.59401 N, residual +6.02309 N.
This follows the hold with the largest prediction error, so that worst error
must not be attributed to a calibration miss at its own start. Every source
model and start-argument immutability flag passes, 46/46. The actual command,
previous command, current pose/velocity/normal/point and source indices match
the saved native inputs. Calibration is diagnostic and excludes no sample.

## Decision and limits

The registered model screen stops conditional gain redesign. The current
estimated-plane/private-MuJoCo model is not accurate enough in these changing
velocity components to use this audit as support for a slope-conditioned LQR
candidate. This does not prove the native LQR causes the departure, establish
that its gains are optimal, or isolate whether local-plane simplification,
contact calibration, simulator differences or another modeling detail produces
the mismatch. No new estimator, production/default change or live Gazebo trial
is introduced. Preserve the model's partial predictive benefit alongside the
failed gates rather than relaxing the screen after seeing the outcome.

The primary analysis source/rules remain unchanged from registration. This
post-score explanation summarizes existing primary/descriptive outputs; the
original closed report and artifact manifest remain untouched.

Evidence: [primary report](completed_stage01/report.json),
[plot](completed_stage01/local_prediction.png),
[PDF](completed_stage01/local_model_assessment.pdf),
[source/input receipt](completed_stage01/registered_before_arrays.json).
