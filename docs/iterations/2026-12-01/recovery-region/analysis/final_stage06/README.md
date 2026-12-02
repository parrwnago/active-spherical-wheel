# I-117 — measured body-recovery map

**Caption revision 06:** adds the requested initial velocity conditions to each
standalone map. Stage 05 and its source/figures remain preserved; no numerical
result or physical episode changes. Actual release states retain the native
1 microsecond reset effect described below.

**Completed:** 465 valid 10-second histories for 468 selected unique starts.
Of the valid histories, **443 meet every body/position settling criterion,
22 stay upright but do not settle, and none reaches the fall criterion**.
Three original startup failures remain visible gaps. This is an empirical
finite-time map, not a certified nonlinear region of attraction.

**[Both recovery maps, PDF](recovery_maps.pdf)** ·
[Tilt map SVG](recovery_tilt.svg) · [Tilt PNG](recovery_tilt.png) ·
[Rate map SVG](recovery_rate.svg) · [Rate PNG](recovery_rate.png) ·
[Illustrative traces PDF](representative_recovery_traces.pdf)

The physical model is Gazebo Harmonic/DART on a level plane with **gravity
9.81 m/s²**, unchanged native N control and momentum-based contact inference
from ideal simulator state measurements,
0.6 m/s operating belt caps and the original 0.3 m/s design templates. It is
not a Mars-gravity study or hardware evidence. The ordinary shaft-row gain
anchor remains −1 rad for every start; the physical shaft poses differ below.

## What was tested

The first grid varies two lean directions, roll and pitch, from −8 to +8 degrees
in 2 degree steps, with initial velocities zero. The second varies roll over
the same grid and body roll rate from −40 to +40 degrees/s in 10 degree/s steps,
with pitch zero. Other state coordinates and estimator initialization follow
the frozen protocol. Requested and actual release states are recorded separately
because the native reset includes a 1 microsecond physical step.

| Tilt slice / initial shaft phase | Valid histories | Settled | Upright, unsettled | Startup gaps |
|---|---:|---:|---:|---:|
| Shell A / +0.30 rad | 80 | 58 | 22 | 1 |
| Shell B / −1.00 rad | 80 | 80 | 0 | 1 |
| Belt A / +π/2 rad | 80 | 80 | 0 | 1 |
| Belt B / −1.60 rad | 81 | 81 | 0 | 0 |

The tilt view therefore contains **299 settled, 22 unsettled and 3 invalid**
points among 324 planned starts. Every valid rate-view point settles: **81/81
for shell A and 81/81 for belt A**. Those 162 rate positions include 18 exact
zero-rate reuses from the tilt grid, so there are **144 new rate episodes**.
The disjoint totals are 321 valid tilt episodes plus 144 new rate episodes,
not the sum of the two figure counts.

The shell-A tilt slice contains unsuccessful body/position recoveries inside
the tested grid. All other valid tilt starts and all rate starts pass. For
those all-passing slices, **no unsuccessful recovery boundary was observed
within the tested grid**; the three setup gaps remain unknown. Neither the
grid edge nor a complete centered square is a maximum recoverable angle.
There is no interpolation between tested points.

## What counts as a recovery

The robot must avoid the declared fall condition and, throughout the final
two seconds of its 10-second run, satisfy all four strict bounds:

- tilt from upright below 0.5 degrees;
- distance from its fixed XY goal below 20 mm;
- horizontal speed below 20 mm/s;
- full platform angular speed below 0.05 rad/s.

All 22 unsettled cases fail the tilt bound. Of those same cases, 12 also fail
goal distance, 8 horizontal speed and 8 platform angular speed. These counts
overlap and must not be added as separate failed trials. Completion, avoiding
a fall and satisfying the settling criteria are different outcomes.

Internal joint rates are not acceptance gates. Among the 443 successful
histories, the largest final-window absolute shaft, shell-A and shell-B speeds
are respectively **0.0592, 0.3504 and 0.8162 rad/s**, in different cases.
Thus “settled” means the declared body/position task conditions, not full-state
rest or convergence of every internal coordinate. Heading and material angles
also need not return to their original values.

## A plain-language example

For shell A, a start at roll −4 degrees and pitch −2 degrees recovers. Its
final-window maximum tilt is 0.000917 degrees and goal error 0.0234 mm.
Swapping the lean to roll −2 degrees and pitch −4 degrees leaves the body
almost motionless but still tilted by up to **1.166 degrees** and **26.334 mm**
from the goal. Both starts are about 4.47 degrees from upright.

The [trace figure](representative_recovery_traces.pdf) shows why “stays upright”
is not enough and why one maximum lean angle would be misleading. This pair is
selected after observing outcomes by the deterministic rule in the
[selection receipt](representative_selection.json). It illustrates the result;
it does not isolate which controller/contact mechanism causes the difference.

## Preserved setup failures and the rate revision

The original tilt gaps are:

- shell A: roll 0, pitch −8 degrees;
- shell B: roll −6, pitch +6 degrees;
- belt A: roll +4, pitch −8 degrees.

Each has process exit 139 before a recorded controlled initialization/history.
They are simulator startup failures, not physical falls, and the original
points remain invalid. A separate isolated diagnostic repeat is not merged
into this map.

The first eight nonzero-rate attempts stopped at release validation before any
control rows were recorded. Their internal joint reset-speed change slightly
exceeded the initial mixed-unit 0.001 threshold. A separately frozen runner
revision replaces that one check with distinct linear, body-angular and
internal-joint tolerances. It does not change the physical reset, controller,
requested initial states or final settling criteria.

The [overlay validation](rate_overlay_validation.json) verifies all 468 case
specifications exactly match, with unchanged physical/controller conditions,
model/plugin bindings and native sources. Only the runner source and two
release-validation metadata fields change. Original tilt and zero-rate
histories come from `candidate_prepare_stage01`; the 144 nonzero-rate histories
come from `rate_prepare_stage02`. The eight earlier zero-control setup errors
remain in `earlier_precontrol_setup_attempts` in the report. They are not erased
or counted as eight additional successful recoveries.

## Evidence and reproduction

[Numerical report](report.json) · [Case metrics CSV](case_metrics.csv) ·
[Exact executed analysis source](executed_analyze-recovery-region.py) ·
[Input registration](registered_before_analysis.json) ·
[Artifact hashes](artifact_manifest.json) · [Reduction method](../METHOD.md) ·
[Plain-language explanation of the earlier poster metrics](../PLAIN_LANGUAGE.md)

Independent state reduction agrees with every saved outcome. The largest
final-window metric difference from the logger is 1.18×10⁻⁸ degrees; small
quaternion/rotation numerical differences do not change any classification.
All 465 valid histories have 2,001 contiguous 5 ms rows and 401 rows in the
fixed final window. Applied bounds are checked separately. These are checks
on the recorded episodes, not additional simulations or a full repository test
suite. Visual review confirms readable final maps and explicit setup gaps.

From the repository root, reproduce into a fresh output directory:

```bash
.venv/bin/python scripts/analyze-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_region_analysis_reproduction
```

Raw trajectories remain local at the paths bound in the report. This README
is a later reading note outside the analysis-generated artifact-manifest
inventory; that original inventory and the executed source remain unchanged.
