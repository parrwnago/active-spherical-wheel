# I-117: final independent composite audit

**Pass.** The [report](composite_report.json) independently checks **465 selected
completed histories**: **443 settled**, **22 upright but unsettled**, and
**zero recorded physical falls**. Three original tilt cells remain invalid
because their workers failed during Gazebo setup; they are excluded from the
valid-outcome denominator and retained in the report's per-campaign records.

The original tilt view has 321 valid histories among 324 requested cells. The
rate view has 162 valid positions: 144 new nonzero-rate histories plus 18
zero-rate histories reused from the tilt view. Those 18 shared records are
counted once, giving 321 + 144 = 465 unique completed histories. These counts
describe the selected map data, not all auxiliary setup/diagnostic attempts.

The verifier checks both campaigns against their own frozen source/protocol
and input bindings. Their requested case manifests are byte-identical. Only
the runner's startup-velocity validation and related metadata changed; the
controller, physical reset, plugin, model, input limits and settling criteria
did not. The eight earlier rate attempts with startup assertions remain in
the original campaign and have zero control rows.

For **all eight** later matching rate trials, the requested and returned
qpos/qvel arrays are **bit-for-bit identical** to the earlier failed-assertion
attempts. This verifies that the correction changed the startup validation,
not the physical reset state.

Maximum requested-versus-returned reset differences over all selected records:

| Quantity | Observed maximum | Revised startup limit |
|---|---:|---:|
| Linear velocity error norm | 2.07637×10⁻⁵ m/s | 1×10⁻⁴ m/s |
| Body angular-velocity error norm | 1.14619×10⁻⁴ rad/s | 2×10⁻⁴ rad/s |
| Internal joint-rate error, maximum component | 1.05817×10⁻³ rad/s | 0.002 rad/s |

Maximum qpos component difference is 3.49032×10⁻⁷ under the unchanged 10⁻⁵
startup check. Requested and actual states are both retained because the
native reset advances 1 microsecond of physical motion. These startup checks
are distinct from the unchanged final 2 s recovery criteria.

Every completed history passes independent initial-state, quaternion/frame,
reference, 5 ms clock, held-command alignment, clipping and scalar final-window
checks. Each completed final window has 401 samples. The three map cells
without records are exactly the previously preserved shell-A, shell-B and
belt-A setup failures; none is silently replaced by a later trial.

The [executed verifier](verify-recovery-region.py) is frozen beside this report.
No dynamics were run by the verification. This is an audit of the same saved
histories, not additional physical experiments, a full repository test suite,
or a nonlinear region-of-attraction certificate.

```bash
.venv/bin/python scripts/verify-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_final_composite_audit_reproduction
```
