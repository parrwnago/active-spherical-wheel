# I-96 — does the shell-gain lookup cause the late-eight departure?

**Status: completed and analyzed; restricted lookup rejected.**

The changed lookup increases the late departure and transient motion. Keep the
selected native baseline. This specific restriction is not an acceptable fix;
the result does not prove the original gain bank is adequate or establish a
single physical cause of the original departure.

## Completed comparison

Both scientific recordings cover the full 133 s, 26,601 states each, without a
reported physical failure. N reproduces every one of the original 79 fields
exactly. S changes the gain on 218 rows; the first command differs at 102.115 s
and physical state at 102.120 s. Changes begin inside the fixed time gate and
all declared-reference/gain-map and source checks pass.

| Measure | Native N | Restricted S |
| --- | ---: | ---: |
| Event path departure peak, 101.8–106.5 s | 228.549 mm | **235.000 mm** |
| Event native desired-up error peak | 10.237° | **10.782°** |
| Event absolute tilt peak | 14.435° | **15.220°** |
| Event 50 ms root acceleration peak | 6.971 m/s² | **8.982 m/s²** |
| Event total angular-speed peak | 4.243 rad/s | **5.020 rad/s** |
| Whole-route clipped-command exposure | 0.675 s | **1.070 s** |
| Full timed-error peak | 297.669 mm | 264.468 mm |
| Final 2 s maximum goal distance | 7.066 mm | 0.387 mm |
| Final 2 s maximum total angular speed | 0.049673 rad/s | 0.011785 rad/s |

The improved timed error and quieter goal hold do not compensate for worse path
departure, balance and transient motion. Both arms already pass the strict
final position/speed/balance and total-rotation hold in this case. Both fail
the original full-route screen: moving path peak, full timed peak, native-up
peak and planar-speed peak. S adds a **new acceleration failure** against the
unchanged 8 m/s² practical screen. The earlier gap event is outside the gain
intervention and remains unchanged.

This is a counterexample to treating a corrected direct-reaction sign proxy as
a demonstrated control improvement. The intervention changes a whole family
matrix, not one roll coefficient; coupled dynamics, other feedback entries,
weak authority and resulting contact/preparation history remain relevant.
No broader, combined or default-enabled trial of this restriction follows.

The [findings PDF](evidence/analysis/findings_stage02/I96-gain-branch-findings.pdf)
and [event plot](evidence/analysis/completed_stage01/event.png) show the full
tradeoff. The original question and frozen conditions follow below.

- [Event video, 100.5–106.5 s at 1×](../../../../results/gain_branch_consistency_20261128/publication/event_stage01/eight_native_vs_S_event_1x.mp4).
- [Goal-hold video, 123–133 s at 1×](../../../../results/gain_branch_consistency_20261128/publication/goal_stage01/eight_native_vs_S_goal_1x.mp4).

Independent evaluation agrees on all **341 comparisons**: window maxima/RMS/
peak times, strict criteria, first differences and nested gain-change counts.
Both captures contain 3,500 one-millisecond solves, 700 complete control holds,
and no failed holds. These verify the same pair, not additional experiments.
Final test scopes are 17 runner/feature contracts and 4 separate arithmetic
contracts; earlier overlapping runs are not added. All final movie frames decode
and their poses/clocks match the recordings. The first PDF rendering is retained;
stage02 improves explanatory order and spacing without changing numeric results.

I-95's reference correction cannot prevent the original late-eight +0.9
departure: its first saved-state action is 103.615 s, after the observed
102.760 s onset. The robot starts losing its desired-up attitude on a correctly
identified shell. The gain lookup is therefore a separate question from belt
misassignment or the earlier straight reference singularity.

## Hypothesis and declared change

Native scheduling interpolates each support family's gain matrices over its
available calibration phases, then combines families using inferred loads.
Some adjacent shell samples span a region where flat-ground calibration would
instead have selected a belt. On the uneven route a shell can still support the
robot in that region. Interpolating matrices from opposite sides can cancel
parts of the balance feedback. Native effective phase also differs from the
actual shaft encoder angle when the platform leans.

S keeps native effective phase but restricts each loaded shell's lookup to the
existing contiguous calibration branch having the same `cos(shaft)` sign as the
actual shaft. It interpolates or clamps within that branch. Belts, family load
weights and the ordinary shaft row remain native. Near a zero lever or absent
branch, the policy explicitly falls back to native lookup. No new gain values
are fitted and no gain entries are manually sign-flipped.
The selected family matrices change every nonordinary-shaft row and all its
columns, including belt feedback. A trajectory difference would implicate this
lookup policy as a whole; it would not isolate a single roll-gain entry.

The diagnostic `cos(shaft) * (K[shell_A,roll] + K[shell_B,roll])` includes both
motor rows but describes only direct motor reaction about fork roll. It is
**not** the complete ground-coupled input authority, an eigenvalue calculation,
or a closed-loop stability proof. A sign change in this proxy motivates a
physical test; it does not predict the outcome. Branch selection can itself
introduce discontinuities near a lever singularity.

## Frozen comparison and information boundary

Two fresh full 133 s Gazebo Classic/DART runs use the original I-91 eight path,
shaft +0.9 rad, yaw 158°, free heading, original LQR gains and gain-design
limits, experimental 0.60 m/s belt operating caps, [1.5,0.6,0.6] N m joint
bounds, 5 ms control and 1 ms physics. N must reproduce all 79 saved I-91
fields exactly before S launches. No shortened terminal-mask exception applies.

Only S's shell lookup changes during **[101.8,104.2) s**. References, feedback
errors, support/rolling feedforward, momentum observer, contact locator,
normal estimator, preview and clipping retain their native rules. Each live
command checks the declared gain map and unchanged inputs. Exact simulated
body state is allowed; solver contact data remains evaluation-only.

The time gate isolates the known event. Even a good result would require a
configuration-based policy and broader testing before deployment. S's inherited
`native_feedback_boundary_verified` flag is qualified by its explicit sidecar
gain-map checks; it does not mean the gain matrix is unchanged.

Primary windows are 101.8–104.2 s, 104.2–106.5 s, their union, the full route,
and final 131–133 s. Report path/timed/velocity error, own-native and saved-N
desired-up error, absolute tilt, full angular speed, 50 ms root acceleration
with both endpoints in the window, command clipping and original I-91 screens.
Completion and acceptance remain distinct. No outcome-based adoption gate or
threshold search is introduced. Capture all 1 ms solved-contact diagnostics
in 101.8–105.3 s. Fixed films show event 100.5–106.5 and goal 123–133 at 1×.

## Source and setup qualifications

The exact physics protocol is frozen at
`results/gain_branch_consistency_20261128/protocol/frozen_stage01/protocol.json`,
SHA256 `a87e772685a4a2dbe979cd68c0dba07b3dff56a605bdfadaadc7da571d5e42c7`,
binding 109 source and 91 input files. Production core/defaults are unchanged.
Final focused preflights pass 7 lookup, 4 adapter and 6 runner contracts; these
17 cases are separate scopes, not the repository suite.

The first feature stage used floating time comparisons. Before physics,
preflight caught accumulated times just below the two exact boundaries. The
preserved second stage uses integer control indices `20360 <= i < 20840`.
No gain-policy parameter changed.

Primary source/definitions were registered before physics. After launch and
before reading any new arrays, review found the gain-change diagnostic accessor
looked at the outer row instead of its nested `feature` object. Preserve the
original bound source byte-for-byte; a separately registered `evaluate_stage02.py`
corrects only this accessor. This later implementation correction does not
change windows, metrics, policy or gates. Independent arithmetic is separately
registered before array reads.

The initial launcher and S process later terminate with observed status 143,
after the last progress line at 131.995 s. No S precision arrays, summary,
feature ledger or outcome survive. There is no recorded physical failure or
traceback; the initiator of the apparent SIGTERM is unknown. This is an
unscorable interrupted attempt, not a completed scientific result. Preserve
the original campaign and repeat only S in a new output directory with the
same frozen protocol and the already validated N comparator. No source,
parameter, timing window or acceptance definition changes for that retry.

Local evidence root:
[`results/gain_branch_consistency_20261128/`](../../../../results/gain_branch_consistency_20261128/).
Final reports, videos, compact snapshots and archive receipts accompany this
record. Earlier I-95 failures remain preserved in their own iteration.

Reproduce the primary reduction without new physics, restoring the archived
scripts to their original result-owned paths if needed:

```bash
.venv/bin/python results/gain_branch_consistency_20261128/analysis/evaluate_stage02.py \
  --native results/gain_branch_consistency_20261128/campaign/eight_p090_N \
  --candidate results/gain_branch_consistency_20261128/campaign_stage02/eight_p090_S \
  --output results/gain_branch_consistency_20261128/analysis/new_review
```

Use a new output directory. Full local data remains ignored by Git; compact
reports and exact source snapshots are tracked, while archive receipts identify
the raw and portable review bundles. These do not include a complete installed
Gazebo environment or every shared historical prerequisite.
