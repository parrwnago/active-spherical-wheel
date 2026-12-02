# I-117: independent audit of the four nominal holds

All four nominal Gazebo records pass the independent data audit. Each has
2,001 rows from 0 through 10 s, with 401 rows in the final 2 s. All four
settling criteria reproduce the runner's `settled` outcome.

The [report](campaign_report.json) checks every planned initial quaternion,
body-frame velocity, exact sphere tangent height, fixed −1 rad controller
anchor, original 0.3 m/s design bounds and 0.6 m/s operating limits. It verifies
all 468 unique planned cases, the 18 shared zero-rate grid positions, frozen
source/input/plugin bindings and each completed record's hashes.

For the four records it also checks requested/returned initialization, exact
raw first samples, zero reference, 5 ms timestamps, command timing, clipping,
the body-to-world angular-velocity transform and scalar final-window metrics.
Maximum requested-versus-returned qpos difference is 9.72×10⁻¹⁷; maximum qvel
difference is 9.81×10⁻¹¹. These observed nominal differences do not replace
the separate reset checks needed for nonzero initial angular rates.

This is a validation of the **same four nominal episodes**, not four more
physical trials or a full repository test suite. The [executed verifier](verify-recovery-region.py)
is preserved beside its report. No dynamics were run by this audit.

```bash
.venv/bin/python scripts/verify-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --output results/recovery_nominal_audit_reproduction
```

Running that command after more cases finish audits every completed case then
available; it is a later audit and must use a fresh output path.
