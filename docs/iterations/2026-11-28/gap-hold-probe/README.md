# I-94 — does the resting-rim normal hold prolong a moving gap stall?

**Final status: completed causal probe; baseline retained, ablation not adopted.**
The gap-hold rule contributes to the long pause in this case. Suppressing it
shortens the pause and improves local tracking, with more tilt and sharper
later motion. This is a useful mechanism result, not a finished gap controller.

**Initial prephysics status:** preparing one controlled causal probe; no result
at that registration. The original question and design are retained below.
The user requests solving the two-rim gap pause as well as the sideways
deviation. The belt-sensor proposal remains separate and unimplemented.

## Question and source finding

The native controller already locates both rim contacts and stacks separate
world-XY rolling constraints. The averaged XY condition number in I-92 was a
diagnostic; it was not evidence that the native solve discards a loaded rim.
The missing compatibility issue concerns full-3D motion and support transfer.

Another existing behavior is directly testable: when both shells have more
than 5% of estimated total load, the geometry is near the equatorial gap and
actual XY speed is below 0.02 m/s, `_rim_support` asks the normal estimator to
hold its component along the carrier axis. This avoids a documented positive
feedback that can tip a stationary robot onto one rim. The rule does not check
whether a moving reference is requesting travel.

That rule may help maintain a stable two-rim rest while the robot is trying
to move. This is a hypothesis, not a newly established cause of the 10.285 s
pause. The old off-road documentation also describes static gap offsets and
weak breakaway response; that does not establish the current moving-stall cause.

## Frozen diagnostic design, before new physics

- Original I-91 eight +0.9 rad start, yaw 158°, original rough-stress map site,
  original LQR/observer/inferred-contact feedforward and geometric preview.
  Design/gains retain 0.30 m/s belt setup; operating cap remains 0.60 m/s.
  Joint torque limits remain [1.5, 0.6, 0.6] N m; control/physics are 5/1 ms.
- Run a native prefix to physical 45 s and require exact equality of all 79
  I-91 precision fields, with only the explicitly shortened final held mask.
- One treatment: only in **[25,40) s**, if native rim hold is requested and
  desired XY speed exceeds **0.01 m/s**, pass `hold_axis=False` to the normal
  estimator. Keep the 0.2 s rim filter and every other algorithm/limit intact.
  This time window isolates the observed event; it is not a deployable policy.
- Record native requested hold versus actual passed hold, requested velocity,
  normals and rim axis, observer/command timing and physical forces where the
  existing recorder permits. Solver contacts remain diagnostic-only.
- Verify treatment prefix and first changed command/state. A change in filtered
  normal naturally affects desired lean, holding feedforward and preview plane;
  this is one normal-hold-rule ablation, not a lean-only or force-only test.

Primary descriptive outcome: low actual speed <1 mm/s with desired speed
>10 mm/s in [25,40), reporting complete sampled spans and sample exposure.
Compare path/timed error, actual speed, own and saved-native desired-up error,
absolute tilt, full angular speed, 50 ms acceleration, command jumps and
clipping in fixed windows. State at 40 s precedes the release command; 45 s
includes release and subsequent history. Preserve all regressions.

There is **no new controller-adoption gate**. A 45 s prefix of a 133 s route
cannot demonstrate goal arrival or full angular settling. Native parity is a
necessary validity gate before launching the treatment. No parameter sweep,
new sensor, common-carrier force sensor or simultaneous reference modification.

## Relation to the user's control concern

I-77 established a causal contribution of a reference burst to the straight
−1 departure, and I-92 confirms the shared initiating prefix. This is a concrete
controller-side problem, despite correct contact estimation. Other sideways
events have unresolved terrain/earlier-command/control contributions; shell
rotation alone is a kinematic description, not a force-level causal proof.
The gap needs a separate intervention because its load estimates are already
accurate and belts are inactive.

Prior generic damping/bounded allocation, global rim handling changes and
normal/reference interventions had mixed or rejected results. This conditional
hold-rule probe is narrower; it is not a claim that removing rim stabilization
or increasing gains generally solves locomotion.

Source inspection: [native rim hold](../../../../src/spherical_wheel/offroad_control.py#L492),
[normal update](../../../../src/spherical_wheel/contact_sensing.py#L502),
[two-rim records](../../../../src/spherical_wheel/contact_sensing.py#L436),
[stacked XY rolling solve](../../../../src/spherical_wheel/experiments.py#L79),
[historical gap limits](../../../../OFFROAD.md#limits),
[I-92 completed observations](../video-event-audit/README.md).

Exact diagnostic source, registrations and eventual outputs are local under
`results/gap_hold_probe_20261128/`. Primary analysis source/definitions are
registered before physics in `analysis/registered_before_physics.json`.
The source status and eventual outcome will be appended without replacing
this initial question or failed trials.

## Completed result

Both registered Gazebo/DART runs finish 45 s / 9,001 rows with observed exit 0
and no reported physical failure. Each captures 12,500 completed 1 ms solves
over 2,500 holds. The native recording reproduces **all 79 I-91 precision fields
exactly**, except the declared shortened final held-command mask. Treatment
physical/observer history is exact through the first changed command at
**27.905 s**; first changed physical state is **27.910 s**. There are 291
suppressed-hold command rows. No production/default files changed.

| Measure / fixed window | Native | Release moving hold |
| --- | ---: | ---: |
| Near-stationary sampled span | 10.285 s | 1.155 s |
| Low-motion sample exposure, 25–40 s | 10.290 s | 1.165 s |
| Peak path distance, 25–40 s | 86.54 mm | 14.63 mm |
| Peak timed error, 25–40 s | 227.31 mm | 38.85 mm |
| Peak absolute tilt, whole 45 s | 8.38° | 11.37° |
| Peak 50 ms 3D acceleration, whole 45 s | 2.214 m/s² | 5.204 m/s² |
| Peak full angular speed, whole 45 s | 33.29°/s | 59.57°/s |
| Actual command-clipping exposure | 0 | 0.380 s, shell B |
| Timed error at 45 s | 6.76 mm | 23.86 mm |

The native low-motion span is 28.115–38.400 s; the treatment span is
28.115–29.270 s. Sample exposure sums the sampled predicate over its 5 ms
grid cells; last-minus-first sampled duration is reported separately. Neither
claims exact continuous-time duration between physical samples.

The increased movement and much smaller local error establish a causal
contribution from the **normal-hold rule and its downstream control response**.
They do not isolate one torque term. The released estimate changes lean,
holding feedforward and preview plane, then subsequent motion/contact history.
It is not evidence that the released value is a better terrain normal.

Own desired-up peak over 25–40 s improves 3.527→1.791°, but the candidate reaches
**9.055° against the saved native target** and absolute tilt increases. It would
be misleading to call the smaller own-target error uniformly better balance.
At 40 s, timed error is 129.62→14.26 mm; at 45 s it is worse despite continued
path proximity. Both favorable gap performance and later regressions remain.

After 40 s the candidate full angular peak is 1.040 rad/s versus native 0.464.
Its acceleration peaks at 42.040 s; angular speed at 41.305 s. Both arms already
have native/passed hold **false** at 39.995, 40.000 and 40.005 s, so the 40 s
clock boundary does not directly flip the hold. Do not automatically attribute
the later oscillation to an abrupt restoration. Different later histories are
part of the outcome. The 45 s endpoint is still mid-route, not goal settling.

## New physical force context

The native 1 ms recording contains only admitted shell contacts in the fixed
**30–38 s** interval, with no belt/body contacts and no admitted zero-pressure,
nonzero-tangential rows there. At 35.4 s, shell A/B pressures are
3.165/14.974 N; world force vectors are approximately
[+0.30659,−0.34306,+3.20362] and [−0.30520,+0.34449,+15.04320] N. All six
contact normals at that frame are the same. Native axial hold is active.

All admitted signed forces were retained regardless of pressure. Two
zero-pressure tangential shell-B rows occur at the earlier 28.115 s entry
sample, so the fixed-window absence must not be generalized to every entry
instant. These exported force samples are not exact solver-impulse records.
Independent reconstruction of the stated frame/window matches exactly.

This confirms the middle of the native gap pause does not involve hidden belt
traction. It does not validate the observer under every later handover or
explain all other deviations in the suite.

## What to change next, without needing a shell force sensor first

The observer already supplies useful two-rim load information here. Keep its
protection against ambiguous rim-derived directions when the robot is meant
to stand. A cleaner control candidate would explicitly request a **bounded
posture/load transfer** when travel is requested and the wheel remains stuck
on both rims, release one support, then smoothly return to ordinary tracking.
This separates locomotion intent from terrain estimation.

The trigger, selected rim, posture amplitude, rate, command headroom and return
blend must be defined before testing; none is implemented in I-94. A subsequent
policy must use configuration/motion conditions rather than this diagnostic's
25–40 s clock gate, and must be tested across phases and the full 133 s route
including the goal hold. Earlier global estimator/bounds regressions remain
relevant. The separate straight reference burst and late-eight departure are
not solved by this one gap probe. I-93 belt sensing remains only a proposal.

## Evidence, verification and reproduction

- [Final recorded-pose video, physical 27–45 s at 1×, with labelled posthoc tail](../../../../results/gap_hold_probe_20261128/publication/posthoc_tail_stage02/gap_native_vs_hold_release_27_45s_1x_posthoc.mp4)
- [Original registered 27–42 s video, retained](../../../../results/gap_hold_probe_20261128/publication/completed_stage01/gap_native_vs_hold_release_27_42s_1x.mp4)
- [Media selection and caption-correction history](../../../../results/gap_hold_probe_20261128/publication/README.md)
- [Three-page findings PDF](evidence/analysis/findings_stage01/I94-gap-hold-findings.pdf)
- [Full-prefix comparison plot](evidence/analysis/completed_stage01/gap_hold_comparison.png)
- [Primary report](evidence/analysis/completed_stage01/report.json) ·
  [independent report](evidence/verification/completed_stage01/report.json) ·
  [115-quantity agreement](evidence/verification/comparison_stage01/report.json)
- [Force context](evidence/analysis/native_force_context_stage01/report.json) ·
  [independent force check](evidence/verification/native_force_spotcheck_stage01/report.json)
- [Runner protocol](evidence/protocol/frozen_stage01/protocol.json) ·
  [primary registration](evidence/analysis/registered_before_physics.json) ·
  [independent registration](evidence/verification/registered_stage01/registration.json)
- [Curation receipt and local bundle bindings](curation_receipt.json) ·
  [compact manifest](manifest.json) · [final evidence verification](verification.json)
- [Portable video/PDF/context review ZIP](../../../../results/I94-gap-control-review-20261128.zip) ·
  [ZIP contents and hashes](review_bundle_receipt.json) ·
  [exact source archive](exact_sources.tar.gz)

The original video selection was registered before outcomes. Its 301 frames
stop at42s and miss the acceleration peak at42.040s, so a separatelyregistered
posthoc tail extends the review through45s. Final film has361frames/18.05s,
SHA256 `3dd5fa68ce7093a119dd37d7042b8f873c5dad7b93d3b6182f2db0a9f00fc2ea`.
Allframesdecode,sharedcamera/geometry/clockschecked. Firsttailstage retains a
wronggeneric terminalcaption; finalstage02 corrects only45s to **UNHELD**.
Original and supersededmedia/source/receipts remain available. These stages
overlap and theirframecounts mustnotbe added as distinctphysicaldata.

The frozen physics protocol SHA256 is
`493554389ebb4ce1112b746b3a5fa4b2293870961081d99c723ff9dd2a8cdfef`;
105 source and 87 input hashes remain unchanged. The closed campaign seal
binds 1,303 files, SHA256
`17e89657ba76ecfe046f0858c19b953a55ca8de25d2fd0636520619a793afe0b`.
Independent primary comparison agrees on 115 shared scalar quantities within
2.66e−12. Ten selected runner contracts and four separate arithmetic/timing
contracts pass; no full-repository suite claim and no extra physical trial count.
No setup/runtime failures occurred in these two physical processes.

The two evaluators intentionally differ in the window convention for 50 ms
acceleration: primary selects the ending state in the window; independent
requires both interval endpoints inside. Near 40 s, native maxima differ
1.857 versus 1.334 m/s² for that reason. These are not an arithmetic mismatch;
whole-prefix acceleration agrees and is used in the main table. The comparison
source records the exclusion before reading outcome reports.

The child I-76 metadata retains nominal original settings. Outer I-94 metadata
is authoritative for the 45 s physical prefix, 0.60 operating belts and the
single estimator-hook intervention. Do not describe either prefix as a full
133 s route or a completed goal hold.

The complete local archive contains 1,838 regular project members, every
size/hash checked. It is 112,925,068 bytes, SHA256
`2974c6a046881c6d61522a7a4c522498772254e702dfb038d1df3deef17b9dde`.
The separate source archive contains 121 hash-checked members: 105 exact
prephysics sources plus diagnostic, evaluation, media and curation tools.
Those later tools are not mislabelled as sources used by earlier physics.
The review ZIP contains the final caption-corrected video, findings PDF,
context and numeric reports; repository-relative evidence links in its README
require the repository. Videos/raw rollouts remain local; compact evidence is
tracked. Refer to the protocol and original I-91 archive for shared input/cache/
plugin/environment prerequisites, not a claim that the installed environment
is restored by this project archive alone.

Exact source, raw `precision.npz`, `hold_rows.jsonl` and all 1 ms contacts are
local under `results/gap_hold_probe_20261128/`. Compact evidence and the complete
local raw bundle are identified by the curation receipt. Restore the original
I-91/legacy inputs and environment, and use unused output directories for any
new reproduction; completed files deliberately reject overwrite.

```bash
# These original launch commands create new physics, not just a report.
.venv/bin/python results/gap_hold_probe_20261128/runner/launch.py --run
# Existing-data review uses the frozen verifier and explicit completed paths.
.venv/bin/python results/gap_hold_probe_20261128/verification/verify.py --help
```

**Decision:** retain native as the comparison baseline. The hold ablation is
experimental and not adopted. Its strong local benefit is the reason to design
an explicit controlled support transfer, with the tilt, oscillation, clipping
and endpoint regressions retained as requirements rather than hidden.
