# I-119 — additional recovery metrics from existing records

This reduction reuses I-117's final audited report and its 465 matching logger
summaries. It adds **no simulator episode**, controller change or new recovery
criterion. The separate diagnostic episode is excluded; the 18 shared
zero-rate points are counted once.

## Useful extra poster result: recovery speed

Among the **299 successful tilt-grid histories**, the median sustained
settling time is **2.15 s**, the 95th percentile **3.23 s**, and the slowest
successful history **7.36 s**. The latter is shell A at roll 0°, pitch −6°.

Suggested small caption beside the recovery map:

> Successful tilt trials settled in 2.15 s median / 3.23 s at the 95th
> percentile. The 22 upright-unsettled trials remain shown separately.

Here settling time means the first saved time after which all four original
body/task inequalities stay satisfied through the end of the 10 s recording.
It is measured at 5 ms resolution and is conditional on passing the original
final-two-second criterion. It does not promise continued settling after the
recording ends. The 22 upright-unsettled histories have no such accepted time;
the three startup gaps have no controlled record. Do not assign either group
zero seconds or silently discard them from the recovery count.

Four successful nominal holds have zero settling time. Excluding them changes
the tilt median to **2.16 s** and leaves its 95th percentile at **3.23 s**.
Across all 443 successful unique histories, including the added rate sweep,
the median is 2.16 s and the 95th percentile 3.19 s. Mixing that distribution
with the tilt map's denominator would be misleading; use the tilt statistics
when annotating that figure.

## Actuator limits: useful supporting evidence, not the main panel

An applied command reaches at least one modeled operating limit in **102 of
465** valid histories: **100 of 443** successful and **2 of 22** unsettled
histories. Thus **20 of the 22 unsettled trials never reach an applied command
limit**. This observation does not establish what caused their residual tilt
or position error. It does not justify simply attributing unsuccessful recovery
to torque saturation.

Across all episodes, the longest recorded at-limit duration for one actuator
is 95 ms (belt A); shell A/B each reach at most 45 ms in one episode. These are
durations summed over held 5 ms command intervals for the individual actuator,
not necessarily a single continuous interval. Different actuator durations
overlap and must not be added as elapsed episode time. Shaft and belt B never
reach their operating bounds in these records. All normalized applied commands
remain at or below 1.0; this is modeled command clipping, not a measured
hardware torque/speed capability.

These numbers are best kept in a supporting table or oral explanation. The
recovery map, response traces and contact-estimation transition errors provide
a clearer main poster story. No causal saturation, disturbance-rejection or
robustness claim follows from these descriptive counts.

## Definitions and verification

The original gates remain tilt <0.5°, goal distance <20 mm, XY speed <20 mm/s
and full body angular speed <0.05 rad/s throughout the final two seconds. The
simulation uses native N, ideal state measurements, the recorded assumed model,
flat ground and gravity 9.81 m/s². Heading/material angles and internal joint
speeds are not additional settling gates.

The [report](stage01/report.json) includes disjoint timing/limit subsets and
the full comparison conditions. The [case table](stage01/case_metrics.csv)
and [detailed per-case values](stage01/case_metrics.json) preserve the inputs
to each aggregate. All 465 reduced settling times and at-limit durations
match the independently recorded logger summaries exactly. Summary requested
clipping durations are also retained, with separate definitions in the report.

The [verification](verification.json) checks quantiles independently with
sorted order statistics and checks all saved payload hashes. These are checks
on existing evidence, not additional physical tests or a full repository suite.
The [registration](stage01/registered_before_analysis.json) binds the original
report, 465 summaries, exact old/new runner sources and prior reducer source.
The [executed script](stage01/executed_analyze_supplemental.py) is frozen before
the reduction. A read-only exploratory schema error and its correction are
retained in [this receipt](setup_correction.json); it produced no result.

Reproduce from the repository root into a new directory:

```bash
.venv/bin/python docs/iterations/2026-12-01/poster-results-synthesis/supplemental_metrics/analyze_supplemental.py \
  --output results/supplemental_recovery_metrics_reproduction
```

The quantiles use NumPy's linear interpolation convention. Large raw arrays
remain at the I-117 bound locations; no raw trajectory is regenerated here.
