# I-99 — coordinate gap transfer and subsequent balance response

**Status: completed and independently checked. Better moving performance;
goal settling fails. Candidate H is not adopted.** The original design,
prospective criteria and horizon amendment are retained below.

## Completed comparison

Gazebo Classic/DART completes N133s, G45s and H133s without a physical failure.
Fresh N matches all79 original I-91 fields over the full133s; fresh G matches
all79 original I-95 G fields over45s. G's shortened horizon produces no goal
claim. No controller defaults, gains, observer or actuator caps change.

| Common0–45s metric | Native N | Original G | Coordinated H |
|---|---:|---:|---:|
| Observed gap stall, s | 10.285 | 2.815 | 2.865 |
| Local timed error peak, mm | 227.31 | 83.44 | 87.15 |
| Geometric path error peak, mm | 95.38 | 42.16 | 36.49 |
| 50ms3D acceleration peak, m/s² | 2.214 | 5.655 | 3.478 |
| Total angular speed peak, rad/s | .581 | 1.093 | .795 |
| Absolute platform tilt peak, deg | 8.377 | 11.391 | 11.374 |
| Final45s timed error, mm | 6.76 | 37.86 | 38.23 |
| Time with a clipped command, s | 0 | .310 | 0 |

H retains earlier escape and makes the subsequent response gentler than G.
It still fails three prospectively declared paired prefix checks:45s error,
acceleration and angular speed. The complete original I-95 vector also fails
tilt; its rule is preserved alongside the prospective I-99 rule. Do not call
this prefix a pass or erase G's five earlier failures.

| Full133s metric, eight+0.9 | Native N | Coordinated H |
|---|---:|---:|
| Moving path peak, mm | 228.55 | 146.19 |
| Moving path RMS, mm | 32.76 | 38.43 |
| Timed error peak, mm | 297.67 | 153.11 |
| Moving timed RMS, mm | 63.08 | 50.55 |
| Planar speed peak, m/s | .643 | .442 |
| 50ms3D acceleration peak, m/s² | 6.971 | 7.454 |
| Total angular speed peak, rad/s | 4.243 | 1.671 |
| Final2s goal distance maximum, mm | 7.07 | 45.73 |
| Final2s XY speed maximum, m/s | .000373 | .252230 |
| Final2s total angular speed maximum, rad/s | .049673 | 1.577555 |

H passes every original I-91 moving/practical check, both against its used
attitude target and the raw current native target at H's own state. Its raw
desired-up peak/RMS are8.426/1.271deg, versus4.082/.716deg against the used
target. The filter lag is visible. Full-route geometric RMS and acceleration
are worse than N but remain within the original absolute thresholds.
Accumulated absolute world-z rotation is also worse21.81 versus12.61rad.

**H fails both final2s position/speed/balance and full-rotation criteria** in
both target views. Native passes its final hold in this particular case but
fails four moving criteria. Neither passes the complete original screen.
Completion is not acceptance. This is one initial phase and one terrain route,
not evidence of a robust replacement across starts.

## Why a separate goal-release test is warranted

A registered posthoc audit of the sealed N/H recordings finds G's extra lean
is zero throughout123–133s, while H's control-normal filter remains active.
Raw/control separation later reaches2.211deg and changes holding torque by
up to.05386N m. At123s the separation is only.001296deg but body angular speed
is already.4983rad/s. Persistent filtering is therefore a testable contributor
to later goal response, **not an established cause of the initial spin**.
Low planned speed alone would also trigger at114.320s during motion; a stopped
reference must check acceleration too. I-103 separately tests a smooth release
after a sustained stopped reference, retaining H unchanged before that point.

## Evidence and verification

- [Combined gap and goal findings PDF](../../../../results/goal_balance_release_20261129/analysis/findings_stage01/I99-I103-gap-and-goal-findings.pdf)
- [Full N/H comparison,2×](../../../../results/gap_coordinated_recovery_20261129/publication/full_stage01/eight_N_H_full_2x.mp4)
- [Gap N/G/H comparison27–45s,1×](../../../../results/gap_coordinated_recovery_20261129/publication/gap_stage01/eight_N_G_H_gap_1x.mp4)
- [Primary report](../../../../results/gap_coordinated_recovery_20261129/evaluation/completed_stage01/report.json),
  [full-route plot](../../../../results/gap_coordinated_recovery_20261129/evaluation/completed_stage01/full_NH.pdf),
  [posthoc goal audit](../../../../results/gap_coordinated_recovery_20261129/verification/goal_posthoc_stage01/report.json).

Protocol stage02 SHA256
`e3d2991fd5e9e71c50e666a295aba12d2d158211348daa3560bc520211a6df73`;
1990-file campaign seal
`0cd44a6eafe12b9e76611781cf2167f42cc8269a4ac2e0c240026fe9dbc96df5`;
primary report
`5ed44ee9002dc2ebc43be50c450ed7978033e2a4a21340c28c39b077c1abbf5e`.
The prephysics stage01 used-target-only design remains preserved; stage02 added
the raw-current-native strict view before any I-99 physical run. Twenty-three
feature/runner/primary contracts and three physics-environment preflights pass;
independent contracts are recorded separately. Independent reduction agrees
on1109 metric scalars,185 booleans and eight gate vectors, maximum difference
3.55e−15. Full recovery-metadata schema is outside that independent coverage.
All1331 full-video and361 gap-video frames decode, using recorded poses and
shared physical clocks. At45s G is unheld while N/H continue;133s is unheld.

## Original question

I-95 G shortens the gap pause by requesting bounded posture transfer, but later
motion regresses. I-97's extra motor torque barely helps because native balance
feedback largely counters it. Retain the successful escape mechanism and test
a specific recovery change rather than increasing a torque cap.

## Declared H candidate

Reuse the exact I-95 G state machine, settings and adapter. Its trigger still
uses raw observer-derived geometry/loads and native measured state. The native
rim-normal hold remains active. No I-97 drive pulse or I-96 gain restriction.

When G first enters its shift state, lazily initialize a separate control normal
to the current raw filtered estimator normal. Subsequently update it once per
5 ms by a normalized first-order filter with time constant0.2s, the existing
rim-filter bandwidth. Keep it active until reset, including the full route.
There is no entry jump or clock-based release. Dynamic lag remains; a steady
raw direction has no added DC offset.

Use this separate normal for only two balance consumers: the native
normal-to-attitude rule before adding the original G offset, and static holding
feedforward with the current motor axes and unchanged inferred/held load
weights. Keep the raw estimator output for its own state, locator/rolling
records, gain phase, vertical velocity bookkeeping and native preview plane.
No new desired angular-rate reference. Scope the substitutions to the one
native feedback call; pure accessors outside it retain native behavior.

Record raw/control normals, raw native quaternion, same-state unconditioned G
quaternion, control-base and actual used quaternion, both geometric offset
projections, both holding commands and unchanged native state/error/gain inputs.
Changing a control normal does not prove that the contact estimate is wrong.
This is a declared two-consumer control-response experiment, with a possible
cost in compensation of genuine rapid terrain/contact changes.

## Comparisons and prephysics horizon amendment

Original I-91 B060 Gazebo Classic/DART eight +0.9 rad, yaw158°, free heading,
original gain design and torque limits[1.5,.6,.6]N m, experimental belt operating
caps.60m/s,5ms control/1ms physics. Body state is exact simulated state; online
contacts are inferred. Solver contacts/terrain remain evaluation-only.

Run fresh N and H for the full133s, including the original goal hold. Run fresh
G only45s to require exact all79 equality with the historical I-95 G recording.
N requires exact all79 original I-91 full-route equality before H. The initial
proposal was three45s prefixes; before source freeze or new physics, N/H were
extended to133s to test actual arrival/rotation and avoid a redundant full
rerun. Capture1ms contact diagnostics27.5–42.5s in all arms.

Evaluate initial benefit and paired response on the common0–45s only. For this
analysis view, mark its final held row false without modifying raw133s records.
Later native peaks must not relax prefix acceleration/angular/clipping limits.
Evaluate full133s N/H separately against all original I-91 practical and final
position/speed/balance/full-angular-settling criteria. G45s has no goal claim.
For H, score those criteria both against its actually used target and against
the unconditioned native target computed at H's own state. These are labelled
analysis views, not changed physical recordings. A moved target alone cannot
establish an original native-reference I-91 pass. Saved-N target error is a
separate diagnostic, not substituted for H's current native target.

## Prospective criteria and their qualification

Keep I-95 G's stall<=5s, local timed peak<=70% of N, path/RMS/endpoint,
acceleration/angular-speed/clipping and physical-failure rules unchanged.
For I-99 only, replace the old clock-paired tilt rule `min(12deg,N+2deg)` with
an absolute platform tilt limit15deg. The known post-rim native target can
request11.052deg even after G's extra offset disappears; the original G target
projection cap is14deg. The new15deg limit permits that intended posture with
1deg margin and matches the existing final-hold absolute-tilt limit. It is a
prospectively declared study criterion, not a hardware rating or stability proof.

Also report the complete **original I-95 gate vector unchanged**, so the effect
of this one criterion difference remains visible. Do not rewrite G's old five
failures or call it retroactively accepted. Report used-target, raw-current-native
and saved-N desired-up errors, absolute tilt and the G/H late-recovery traces.
No default adoption or full-route acceptance follows from a prefix pass alone.

Exact sources, contracts, protocol, outcomes and media will be appended under
`results/gap_coordinated_recovery_20261129/` and curated here.

## Preserved reading and reproduction evidence

[Compact evidence](evidence/), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), and [curation receipt](curation_receipt.json)
retain both prephysics stages and later verification/media implementations with
their actual timing. The [portable review ZIP](../../../../results/I99-coordinated-gap-recovery-review-20261129.zip)
contains the full133s N/H and fixed27–45s N/G/H videos, combined I-99/I-103 findings
PDF, numeric reports and context; [member hashes](review_bundle_receipt.json)
identify that reading copy. The full local raw archive is
`results/I99-coordinated-gap-recovery-full-evidence-20261129.tar.gz`.

For reproduction, use the preserved `runner/run_case.py` CLI/frozen protocol and
new output paths; first verify fresh N, then fresh G, then H. All original
baseline/terrain/environment dependencies remain required. Repeat numeric-only
checks with the preserved independent verification CLI and a new output
directory. The dense arrays and all failed/setup stages are retained in the raw
archive, while compact sources/settings/registrations allow the design and
calculation choices to be reviewed without rerunning physics.
