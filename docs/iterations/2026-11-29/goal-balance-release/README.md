# I-103 — release the moving control-normal filter at a stopped reference

**Status: completed and independently verified; rejected.** The original plan
and prephysics receipts remain.

## Completed outcome

One new J133s/26,601-state Gazebo/DART episode completes with exit0 and no
physical failure. All79 fields match sealed H before the first changed
reference/command123.255s; physical state, observer and preceding input still
match at that pre-actuation row. First changed physical state is123.260s.
No moving-route improvement is borrowed from a different early trajectory.

| Final2s maximum | H retained filter | J goal release |
|---|---:|---:|
| Goal distance, mm | 45.73 | 103.59 |
| XY speed, m/s | .25223 | .36976 |
| Total angular speed, rad/s | 1.57756 | 2.15875 |
| Used desired-up error, deg | 2.113 | 2.977 |

J's final sample goal error is102.79mm versus H45.73mm. Both still fail final
position/speed/balance and full rotation under the unchanged I-91 screen in
both used and raw-current-native target views. All moving metrics remain
exactly H: pathpeak146.19mm, timedpeak153.11mm and acceleration7.454m/s².
The filter release alone makes the finish worse. Reject J; no default change,
threshold relaxation or claim that removing estimator lag solves recovery.
The released filter is an additional **control** filter, not the observer.

The666-file campaign seal SHA256 is
`9ba1192fc574e1286282e0d81d6cacc7d19d8aa2898f81762941a0235aaf4795`;
[primary report](../../../../results/goal_balance_release_20261129/evaluation/completed_stage01/report.json)
SHA`7d4c3fe7f5ed173af80674a82bd185ba54d0fca212f670e78d43073e19000ae5`.
Read [goal plot](../../../../results/goal_balance_release_20261129/evaluation/completed_stage01/goal.pdf).

Independent reduction agrees on886 metric scalars,174 booleans and six strict
gate vectors, maximum difference3.55e−15. All79 prefix and physical boundary
checks agree. The independent recurrence has zero discrepancy; support-torque
closure error is3.89e−16. Release occurs123.25–123.75s, followed by1851 exact
raw/native-goal rows. Recovery metadata lies outside the independent comparison.
All261 fixed goal-video frames decode; goal123–133s and133s unheld are present.
N/H are explicitly reused I-99 recordings, J is new. Video SHA256
`1c7d1700cb52430f2bb09e17e2b17a84675870a973034a48f634264e9138a753`.
[Watch the complete120–133s N/H/J goal comparison,1×](../../../../results/goal_balance_release_20261129/publication/completed_stage01/eight_N_H_J_goal_1x.mp4).
[Read the combined gap/goal findings PDF](../../../../results/goal_balance_release_20261129/analysis/findings_stage01/I99-I103-gap-and-goal-findings.pdf).

## Original question and approved scope

I-99 H preserves early gap escape and passes every original I-91 moving check
on the full eight+0.9 route, but fails final position/speed/balance and rotation.
Its extra G lean is already zero at the goal. The separate control-normal filter
remains active, so test returning to native balance once the reference stops.
H already rotates at.498rad/s at123s with negligible filter lag. This experiment
does not presume that persistent filtering caused the initial spin.

## Declared J change

Compose the exact frozen I-99 H controller, original G state machine, settings
and dependency sources. After H's first filter activation, require planned
XY speed<=.005m/s, planned acceleration<=1e−12m/s² and G not in shift for.25s
of elapsed control intervals. Then reduce H's.2s control-normal time constant
to zero using a quintic over.5s. At completion, return the exact raw estimator
normal, reset/disable the additional filter and remain native until explicit
controller reset. Preserve goal/activation history across this internal reset.

Only the two H consumers change: base desired attitude and static holding
feedforward. Raw observer/locator/normal estimator, rolling references/records,
gain schedule, vertical velocity bookkeeping, preview and all actuator caps
remain unchanged. No heading/yaw helper, desired angular rate or new gain.
Smooth time constant is not a bound on total reference, torque or acceleration.
Low speed alone is insufficient: saved H first qualifies at114.320s during
motion, whereas low speed and zero acceleration first qualify at123s.

## Frozen comparison plan

Run one fresh J for the full133s eight+0.9/yaw158°, Gazebo Classic/DART,
I-91 B060 native gains/design, experimental operating belt caps.60m/s and joint
caps[1.5,.6,.6]N m,5ms control/1ms physics, exact simulated body state and inferred
online contacts. Reuse the just-sealed I-99 H and N full133s recordings with
explicit source/artifact binding; do not count them as new physical episodes.
J captures1ms diagnostic solves122–133s; H has no equivalent goal force trace,
so paired force claims there are unavailable.

Require every original79 field to match H exactly before the first changed
command. At that row, recorded physical state/observer/previous input must still
match, while the new command/reference may differ. Both horizons are133s;
there is no terminal-row exception. Report all original I-91 full-route checks
against both actual used and raw-current-native targets, with unchanged limits.
The original H0–45s failures remain by construction; this release cannot repair
or retroactively pass that prefix comparison.

Keep a fixed N/H/J120–133s1× movie including the actual123–133s goal hold,
with133s unheld. No fabricated post-stop poses. Register selection before J
outcome reads and qualify later display implementation timing separately.
No physics before feature/contracts/source/protocol freeze and explicit root
GO; all I-102 runs must close first. No automatic default/broader promotion.

Local evidence root: `results/goal_balance_release_20261129/`.

## Implementation and prephysics receipt

Eight final focused feature contracts pass. Two earlier overlapping runs each
had seven passes and one test-expression roundoff failure; both are preserved.
The correction compares the independent time constant within1e−15 and checks
the exact blend using the recorded time constant. Policy sources did not change
because of those test corrections. Exact H/G dependency hashes are verified.

The combined feature/runner/primary set has15 unique passing contracts
(8+5+2), not a repository-wide test count. J's physics-environment preflight
exits0. Protocol116sources/106inputs SHA256
`9b93bac6b64c09f2da6af83a17244831414910ea120dedf75d98df4ddffee188`.
Independent validation has its own registered source and three focused
contracts, separate from the combined15. Root reviews source, frozen criteria
and receipts before authorizing the one detached J133s run. No other physical
job runs concurrently. No retry/retune or default promotion is authorized by
mere process completion.

## Preserved reading and reproduction evidence

[Compact evidence](evidence/), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), and [curation receipt](curation_receipt.json)
retain the exact J implementation, prephysics protocol and later independently
qualified metrics/media. The [portable review ZIP](../../../../results/I103-goal-balance-release-review-20261129.zip)
contains the fixed N/H/J goal video, combined gap findings PDF and reports;
[member hashes](review_bundle_receipt.json) bind that reading copy.
The full local J archive is
`results/I103-goal-balance-release-full-evidence-20261129.tar.gz`.
N/H recordings are reused from the separately archived I-99 campaign and are
not duplicated or counted as additional runs here.

Reproduce with the preserved result-owned runner/frozen protocol into a new
campaign using the original I-99 N/H inputs, terrain and simulator environment.
Repeat only the independent reduction with its preserved verification CLI and a
new output directory. Closed stages are never overwritten. Dense arrays remain
in the full raw archives, while exact source/settings/registrations and summary
reports are tracked here for review.
