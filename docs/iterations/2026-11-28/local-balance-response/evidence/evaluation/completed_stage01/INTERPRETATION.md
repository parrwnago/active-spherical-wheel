# I-90 local model assessment

Decision: **STOP_LOCAL_MODEL_INADEQUATE**.

This assesses a five-millisecond estimated-plane plant prediction at supplied recorded native states. It is not a new controller experiment or proof that the LQR gains cause the recovery excursion.

| Quantity | Actual increment RMS | Prediction error RMS | Prediction error max |
| --- | ---: | ---: | ---: |
| World linear velocity (m/s) | 0.0035986074 | 0.0020564484 | 0.010459928 |
| World angular velocity (rad/s) | 0.017155474 | 0.00654535 | 0.019445542 |

Predicted-versus-actual up error: RMS0.0011004563°, maximum0.0029709574°.

Every registered anchor is retained, including empty-contact solves and load-calibration misses. Calibration is diagnostic and cannot excuse prediction error. Actual/predicted body angular velocities are converted to world axes using each own endpoint attitude.

A STOP prevents conditional gain redesign under this model. A PASS permits only the next model/gain investigation; it does not validate input derivatives, multistep forecasts, observer/reference feedback or switched-contact stability.

Evidence: [report](report.json), [plot](local_prediction.png), [PDF](local_model_assessment.pdf), [input/source receipt](registered_before_arrays.json).
