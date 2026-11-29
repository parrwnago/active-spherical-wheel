# I-110 physics audit — completed saved-data diagnosis

No physical episode, controller change, new estimator replay or acceptance gate
was introduced. This exploratory audit follows known I109 outcomes, freezing
its own source/definitions/inputs before numeric payload reads. Native flat,
ramp and bank cases are all included, over full0–32.5s, fixed focus5–13s and
eight fixed1s focus bins. Root's common onset scope remains unchanged.

Primary evidence: [report](completed_stage01/report.json),
[bank plot](completed_stage01/bank_N/focus.png),
[bank plot PDF](completed_stage01/bank_N/focus.pdf),
[source registration](registered_stage02/registration.json),
[focused contracts](contracts_stage01/receipt.json), and
[completion receipt](reading_stage01/completion_receipt.json).
Each case has `substep_signals.npz` and `hold_signals.npz` in its output folder.
The latter uses completed hold endpoints and compares observer row `hold+1`.

At the fixed8.72s bank clock, displacement from5s satisfies the signed identity:

`root Y −28.8825mm = whole-COM Y −16.1876mm + root-relative Y −12.6948mm`.

At the descriptive2mm onset6.82s, the terms are−2.0320=−.9696−1.0625mm.
These are kinematic decompositions, not motor/terrain causal shares. Whole-COM
motion remains real; visible root displacement cannot all be called whole-robot
translation or all be dismissed as posture change. The later negative-vY peak
is selected by the frozen control-row rule, not by editing an outcome window.

For bank focus, all-signed and admitted five-solve force closure both have
RMS0.000161572N/max0.002505819N. Interval observer-force error RMS is
0.000123671N; filtered physical versus observer intrinsic-normal RMS is
0.002350deg. Controller versus pressure-facet normal RMS0.591661deg/max
2.741447deg describes different subsequent/geometric observables. It is not
evidence that the momentum force estimate has that angular error. The primary
report's `closure_all` is at1ms; compare independent5ms results to the explicit
`closure_all_5ms_N` field. Residual sign is net force minus momentum rate.

All signed contact rows are retained for primary closure, with admitted/native
pressure-admission masks kept separately. Zero-normal tangential rows matter.
Forces times1ms are sampled impulse estimates, not exported solver impulses.
The COM model reads the captured four-body masses/offsets and rejects unsupported
topology; [exact input-model reading copies](reading_stage01/models/) preserve
their hashes. Independent verification uses separate MuJoCo kinematics.

The source/register stage01 failed before numeric payload reads because it
looked for the seal inside its own member list. [Failed source/evidence](registered_stage01/)
is retained. Stage02 separately checks the seal hash and validates actual
members. Four registered synthetic arithmetic contracts then passed. The
canonical-environment reduction exited0; sources/inputs stayed unchanged.

Reproduce only after restoring all bound dense I109 inputs and model paths:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_entry_diagnosis_20261129/physics_audit/audit.py \
  --output results/bank_entry_diagnosis_20261129/physics_audit/reproduce_01
```

Use a fresh output directory; do not rerun registration over closed stages.
Relocated source copies are for reading until restored to their registered
repository-relative paths. This command does not launch or step Gazebo.
