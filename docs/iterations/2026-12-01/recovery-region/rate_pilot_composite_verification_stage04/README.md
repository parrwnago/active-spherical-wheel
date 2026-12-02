# I-117: independent rate-pilot and composite audit

Both extreme shell-A pilots (initial roll −8 degrees, body roll rate −40 or
+40 degrees/s) complete 10 s and meet all four final-window settling criteria.
The [composite report](composite_report.json) verifies the 321 valid original
tilt records plus these two new rate records. The rate view also reuses 18
zero-rate tilt records; these are not additional physical episodes.

The earlier eight rate attempts failed a startup assertion before any control
row. That assertion compared a maximum across linear and angular velocity
components against one mixed-unit threshold. The revised validation checks
linear error norm below 0.0001 m/s, body angular error norm below 0.0002 rad/s,
and internal-joint error below 0.002 rad/s separately. Controller, physics,
requested initial states, reset microstep and settling criteria are unchanged.

For both pilots, requested **and returned** qpos/qvel arrays are bit-for-bit
identical to their corresponding earlier failed-assertion attempts. This
confirms that this validation revision did not change the reset motion. The
report also verifies that the full cases manifest is byte-identical across
the campaigns and that every physical/controller source and plugin binding
is unchanged; only the runner's validation code and related metadata differ.

Independent checks confirm each pilot's 2,001-row clock, 401-row final window,
body/world angular frame, command history, clipping and scalar criteria.
Every earlier invalid process/setup attempt remains recorded under its own
source and campaign. These are verification checks of the same episodes,
with no new physics launched by this audit.

The [executed verifier](verify-recovery-region.py) is preserved. To audit the
eventual complete composite into a fresh directory:

```bash
.venv/bin/python scripts/verify-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_composite_audit_reproduction
```
