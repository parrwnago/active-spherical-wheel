# I-91 — the fixed baseline across more map trajectories

Status: **completed; LIMITATIONS_REMAIN. All nine physical runs finish, one passes every required screen.**
The baseline remains fixed. Under the user's requirement to stop rotation as
well as track, balance and arrive, this suite is not consistently acceptable.
It provides a reproducible baseline and a clean successful arc case, with the
remaining limits preserved for presentation.

- Full three-phase videos at **2×**: [straight](../../../../results/baseline_trajectory_suite_20261128/publication/completed_stage01/straight_three_phases_2x.mp4)
  · [quarter-turn arc](../../../../results/baseline_trajectory_suite_20261128/publication/completed_stage01/arc_three_phases_2x.mp4)
  · [figure-eight](../../../../results/baseline_trajectory_suite_20261128/publication/completed_stage01/eight_three_phases_2x.mp4).
  Columns are −1.0, +0.3 and +0.9 rad. Full planned schedules and original goal
  holds are retained; all nine actually complete their holds.
- [Findings PDF and route plots](evidence/curation/summary_stage01/I91-fixed-baseline-trajectory-findings.pdf)
  · [straight plot](evidence/evaluation/completed_stage01/straight_comparison.png)
  · [arc plot](evidence/evaluation/completed_stage01/arc_comparison.png)
  · [eight plot](evidence/evaluation/completed_stage01/eight_comparison.png)
- [Canonical report](evidence/evaluation/completed_stage01/report.json)
  · [Independent report](evidence/verification/completed_stage01/report.json)
  · [171-scalar / 117-decision comparison](evidence/curation/comparison_stage01/report.json)
- [Video/PDF/report/context handoff ZIP](../../../../results/baseline_trajectory_suite_20261128/curation/review_bundle_stage01/I91-best-baseline-trajectories.zip)

## Result and practical meaning

All **9/9** runs complete without a physical failure. All last recorded goal
errors are below **13.245 mm**. That endpoint result is encouraging, but the
full final-two-second checks find **7/9** hold goal position, speed and balance,
**2/9** also settle full platform rotation, and **1/9** meets the complete
motion-plus-settling screen: **arc, +0.9 rad**.

| Route / shaft start | Moving path RMS / peak | Final goal error | Final 2 s angular max | Position/speed/balance held | Required full stop | All screens |
| --- | ---: | ---: | ---: | --- | --- | --- |
| straight -1.0 rad | 39.53 / 151.01 mm | 8.001 mm | 16.965°/s | No | No | Fail |
| straight +0.3 rad | 32.57 / 124.60 mm | 1.265 mm | 17.259°/s | Yes | No | Fail |
| straight +0.9 rad | 18.32 / 59.72 mm | 2.131 mm | 16.742°/s | Yes | No | Fail |
| arc -1.0 rad | 10.91 / 33.38 mm | 1.956 mm | 28.950°/s | No | No | Fail |
| arc +0.3 rad | 7.75 / 25.33 mm | 13.245 mm | 4.811°/s | Yes | No | Fail |
| arc +0.9 rad | 13.54 / 39.13 mm | 7.279 mm | 0.207°/s | Yes | Yes | Pass |
| eight -1.0 rad | 15.20 / 44.29 mm | 0.877 mm | 6.148°/s | Yes | No | Fail |
| eight +0.3 rad | 32.21 / 231.45 mm | 0.354 mm | 3.124°/s | Yes | No | Fail |
| eight +0.9 rad | 32.76 / 228.55 mm | 7.066 mm | 2.846°/s | Yes | Yes | Fail |

The arc +0.9 case is the cleanest scoped demonstration: moving path RMS/peak
13.54/39.13 mm, final goal 7.279 mm, terminal total angular peak 0.207°/s.
That supports this tested condition; it does not establish phase-independent
or whole-map reliability.

The selected eight −1 baseline retains good tracking: path RMS/peak
15.20/44.29 mm and final goal error 0.877 mm. Its only failed performance check
is rotation settling: final-two-second total angular peak **6.148°/s** versus
allowed **2.865°/s**. Historical world-Z peak is 6.095°/s; these are different
quantities. The record exactly matches all 79 old B060 fields.

The other eight starts are more problematic during motion. +0.3/+0.9 have
geometric peaks **231.45/228.55 mm**, timed peaks 291.47/297.67 mm and speed
peaks 0.649/0.643 m/s. +0.9 also slightly exceeds the 10° native-up peak band
(10.237°). Both still return near the goal. +0.9 passes the final full-stop
band only narrowly, 2.846°/s versus 2.865°/s, while failing earlier motion
checks; it is not an overall accepted case. +0.3 retains 3.124°/s rotation.

The three straight runs retain about **16.7–17.3°/s** terminal angular motion.
Straight −1 and arc −1 also fail the final translation-speed band: peaks
46.6 and 79.4 mm/s, despite ending only 8.0 and 2.0 mm from the goal.
Arc +0.3 holds position/balance but retains 4.811°/s rotation. A close final
point must not be presented as a settled robot.

All nine meet the moving geometric-RMS and timed-RMS limits. Failures involve
transient peaks, two residual translation cases and continued rotation; the
complete per-case failure list stays in the report. The straight −1 path peak
151.014 mm misses its 150 mm band by about 1 mm; retain the exact failure
rather than changing that threshold. It also has substantive stopping failures.
Actual clipping lasts 0.145 s there, 0.010 s for straight +0.3 and
0.720/0.675 s for eight +0.3/+0.9; other runs have none. These durations are
diagnostic, not a proven explanation for every departure or continued spin.

**Decision:** keep the baseline unchanged as requested. It demonstrates repeated
traversal, useful average tracking and near-goal return, but fails broad
acceptance under the stated stopping requirement. No phase is removed, no
threshold relaxed and no further controller/estimator candidate is introduced.
A presentation can show the successful arc alongside these concrete limits;
it should not claim all four objectives are reliably solved.

## Fixed experiment

Use the best-tested I-82 B060 native controller: gain-scheduled LQR, momentum
observer, inferred-contact rolling/holding feedforward and the existing 120 ms
geometric incoming-drive preview. Body state is exact simulated state, as the
user permits; live contacts, normal and loads remain inferred. Solver contacts
and terrain are evaluation-only. Heading is free, with no heading helper.
Original model/configuration and gains retain 0.30 m/s design belt limits;
physical and mirror operating limits remain 0.60 m/s. There is no new controller,
contact estimator, model forecast, camera, gain tuning or default change.

Nine fresh Gazebo/DART runs use the original I-76 map, sites and analytic routes:

| Route | Starts (shaft rad) | Initial yaw | Full duration | Original terrain designation |
| --- | --- | ---: | ---: | --- |
| Straight | −1.0, +0.3, +0.9 | 113° | 45 s | Moderate |
| Quarter-turn arc | −1.0, +0.3, +0.9 | 113° | 45 s | Moderate |
| Figure-eight | −1.0, +0.3, +0.9 | 158° | 133 s | Rough stress |

Each includes 3 s startup and the original ten-second goal hold. Straight/arc
move for 32 s; the eight for 120 s. This is one tested area of the Mars map,
not a claim of coverage over the entire yard. The eight remains outside its
original moderate-terrain screen; it is not relabeled as moderate or moved
to an easier area. All nine cases run regardless of performance.

The lead eight−1 must exactly reproduce all 79 old B060 logged fields before
the other launches. Serial isolated processes retain one physical run per case.
Control is 5 ms and Gazebo physics 1 ms. New substep instrumentation is omitted;
full precision records, original truth-boundary guards and command ledgers stay.

## Required acceptance

The user explicitly requires path following, balance, arrival AND rotation
settling. Final two seconds must simultaneously satisfy goal distance ≤20 mm,
XY speed ≤20 mm/s, native desired-up error ≤2°, absolute tilt ≤15°, and total
platform angular-speed norm ≤0.05 rad/s (2.865°/s). This includes yaw and tilt
rotation, without specifying a desired heading angle. The older world-Z-only
four-condition settling test is reported separately. Failure within the ten-
second hold does not prove the robot could never settle after a longer wait.

The fixed full-run demonstration screen also requires moving geometric RMS/peak
≤50/150 mm, moving timed RMS ≤75 mm, full timed peak ≤250 mm, native-up peak/RMS
≤10°/3°, absolute tilt peak ≤25°, XY speed peak ≤0.5 m/s and 50 ms wheel-centre
3D acceleration peak ≤8 m/s². Saturation durations, transient spin and recovery
band excursions remain visible. These are predeclared engineering preferences,
not hardware limits, a stability certificate or the user's visual approval.

Geometric distance uses the fixed 4,097-point path polyline. At the eight's
crossing it can hide wrong progress, so timed tracking is screened too. Only
all nine case screens qualify broad acceptance of this suite. Case successes,
position/balance stops and continued rotation remain separately reported.

## Execution and source qualifications

Numerical rules and the initial runner are frozen before the first physical
run. Analysis, independent verification and video source register separately
before reading new outcome arrays. Original B060 eight−1 residual spin is
already a known limitation before this campaign; no new threshold is chosen
to hide it.

Lead eight−1 completes all 133 s / 26,601 samples and exactly reproduces all
79 B060 fields. It writes valid outcome, capacity, parity and artifact records,
then its final console JSON print throws on numpy.bool_. Preserve actual exit 1
and that traceback. Root independently checks all 540 original manifest members;
there is no physical rerun. A safe-console-only fix and one additional contract
are frozen for the remaining eight runs. Controller, physics, reference, bounds
and criteria are unchanged. Source stage01 belongs to the lead; stage02 to the
remaining wrappers. A final console error is distinct from a failed robot run.

Both analyses agree on 171 scalar metrics and 117 corresponding decisions;
maximum numeric discrepancy is 6.64e−12. Independent integrity checks
pass for all nine cases, with one common numerical gain-bank identity and 79-field lead parity.
These are metric/record checks, not extra physical experiments. Forty-two
selected contracts pass (13 runner, 13 evaluation, 8 independent, 8 media);
repeated earlier stages overlap and are not added as extra tests or a full
repository-suite claim.

Initial physical source registration binds 98 sources / 69 inputs. Remaining-
case stage02 binds 101 / 80, the saved lead and its verified recovery record.
Definitions are fixed before physics; downstream source freezes occur before
new array reads. The closed campaign seal binds 4,894 files, SHA256
`717386a32e0dc91392128906a0f2945210368ff52b8d3ff2a826c020d67418dd`.
All eight resumed processes exit 0; the lead's actual exit 1 remains explicitly
retained as a post-record console failure, with valid physical completion.

## Reproduction and preservation

Restore named raw/source prerequisites to their original paths and use the
recorded environments. Existing stages refuse overwrite. A fresh reproduction
needs a new namespace/registration, or restoration of the corresponding exact
source stage; current scripts are not a license to overwrite historical runs.
Main campaign commands, with all paths resolved for downstream tools:

```bash
.venv/bin/python results/baseline_trajectory_suite_20261128/protocol/register.py
.venv/bin/python results/baseline_trajectory_suite_20261128/protocol/launch.py
# Recorded console-only recovery, reusing the verified completed lead:
.venv/bin/python results/baseline_trajectory_suite_20261128/protocol/register_stage02.py
.venv/bin/python results/baseline_trajectory_suite_20261128/protocol/resume_stage02.py
.venv/bin/python results/baseline_trajectory_suite_20261128/protocol/seal_stage02.py
.venv/bin/python results/baseline_trajectory_suite_20261128/evaluation/evaluate.py --runs /home/parrwnago/active-spherical-wheel/results/baseline_trajectory_suite_20261128/campaign/runs --seal /home/parrwnago/active-spherical-wheel/results/baseline_trajectory_suite_20261128/campaign/outputs_sealed.json --output /home/parrwnago/active-spherical-wheel/results/baseline_trajectory_suite_20261128/evaluation/completed_stage01
```

Independent verification and rendering command lines, source stages and input
bindings are preserved in their compact receipts. Videos use recorded Gazebo/
DART poses with MuJoCo display only, one fixed camera across all nine traces,
no body stabilization or progress realignment. No extra motion is simulated.
Large raw physics and encoded videos are in the named local archive/bundle;
compact reports, plots, PDFs and exact source stages are tracked in Git.


The local raw physics/source archive is
`results/baseline_trajectory_suite_20261128/curation/raw_evidence_stage01/i91_full_evidence.tar.gz`:
5,379 regular members, 537,553,471 bytes, SHA256
`1db5435f14cd3722c7669ed64fdfa0b05d7b4fabc35f44b5dbd52fd25a94181b`.
Every member's size/hash is verified. It includes the frozen numerical gain
cache, both simulator plugins, declared data/model prerequisites and exact
source stages; installed environments are separate. The final encoded media,
display scene and QA output are excluded from that archive and supplied through
the named video bundle/compact media receipts. Large per-frame display records
remain local in publication/completed_stage01; no scientific data is replaced
by a rendering. Later human-facing annotations are retained in the compact
record and handoff ZIP.


The compact snapshot contains 157 evidence files plus its
[manifest](evidence/manifest.json) and a
[218-member exact source/diagnostic archive](evidence/source-and-diagnostics.tar.gz).
[Final visual review](evidence/publication/visual_review_stage01/report.json)
records all 2,233 decoded frames and 17 inspected peak/tail stills. Straight,
arc and eight contain 451/451/1,331 frames, lasting 22.55/22.55/66.55 s at 2×.
All nine actual recorded goal holds and raw/display geometry checks pass.
The independent named robot subtree has four bodies and 111 geoms per case.
These are display/provenance checks, not extra controller-success tests.
