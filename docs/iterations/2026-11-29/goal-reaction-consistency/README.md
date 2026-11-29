# I-105 — allow unloaded hemispheres to act as reaction wheels at the goal

**Status: completed and independently verified. All12 unchanged performance
checks pass in both target views for this one configuration. Research candidate
retained; defaults unchanged.**

## Completed primary result

One new L133s/26,601-state Gazebo Classic/DART episode completes with exit0
and no physical failure. All79 K/L fields match before first private-reference/
command effect123.255s. Physical/observer/previous-input state remains exact at
that pre-actuation row; first changed state123.260s. All18 contracts, source/
input bindings, private-cache/heading scope and11,000 solve/2,200hold checks pass.

| Full-route / final2s metric | Native N | H | K | L |
|---|---:|---:|---:|---:|
| Moving path peak, mm | 228.55 | 146.19 | 146.19 | 146.19 |
| Moving path RMS, mm | 32.76 | 38.43 | 38.43 | 38.43 |
| Timed error peak, mm | 297.67 | 153.11 | 153.11 | 153.11 |
| Whole50ms3D acceleration peak, m/s² | 6.971 | 7.454 | 7.454 | 7.454 |
| Final2s goal distance maximum, mm | 7.07 | 45.73 | 47.82 | .0487 |
| Final2s XY speed maximum, mm/s | .373 | 252.23 | 297.97 | .0358 |
| Final2s platform3D angular-speed maximum, rad/s | .049673 | 1.577555 | 1.390390 | .000872 |

L meets the declared path/balance/arrival/platform-rotation performance screen
in both **used** and **raw-current-native** attitude-target views. Original
native-only `free_heading` remains false, with its `INVALID_EVIDENCE` label
preserved separately from explicitly verified new-policy validity. No original
performance threshold changes. This is a pass for the declared experimental
policy, not a claim of identical native free-heading control.

Position/speed/balance remain continuously within the goal band from123s.
Full platform settling begins125.09s,2.09s after the planned stop; its required
2s dwell is confirmed127.09s and has no subsequent exit through133s. Final
sample goal error is.0114mm. These very small errors are simulation results
using exact body state, not hardware accuracy evidence.

The earlier G/H change provides the moving benefit: gap pause10.285→2.865s
and pathpeak228.55→146.19mm. **L changes only goal behavior.** Moving RMS and
whole acceleration are worse than N within the original absolute thresholds.
The old H paired0–45s failures remain unchanged. Do not credit goal reference
masking with an earlier trajectory improvement or retroactively pass old gates.

The669-file campaign seal SHA256 is
`2b15e786848f2a7d4a584d1cbb982fcc88913ee4fd042b91a4d041021f602a6d`;
[primary report](../../../../results/goal_reaction_consistency_20261129/evaluation/completed_stage01/report.json)
SHA`464d49fde86ea4999139c7cdbcf7741a87206e02e0ba215ea15c37d0f8e2722f`.

## What is still unresolved

The controlled K/L comparison supports the contradictory unloaded-rotor rate
objective as a contributor to failed goal recovery in this case. It does not
establish a general solution across initial phases, terrain or contact transitions.
The straight-path departure is a separate unresolved issue; the rejected M
allocation study is not combined with L.

**Large pre-goal requests remain infeasible.** A registered posthoc held-input
audit finds shaft/shell-A requests−188.947/+238.200N m at73.655s, clipped to
−1.5/+.6N m. Their rolling joint-rate references are−826.309/+2976.011rad/s,
versus measured+.481/+.162rad/s. This history is identical H/K/L, before the
new goal mode. Whole clipped exposure is.610s; L's123–133s goal has zero clipping.
Passing the12 performance checks does not repair this allocator/total-command
feasibility problem or make the LQR hard constrained. Read the
[timed request audit](../../../../results/root_progress_review_20261129/raw_requests_stage01/report.json).

Whole acceleration7.454m/s² at66.92s, speed.442m/s at73.915s and absolute
tilt12.468deg at101.555s are inherited moving peaks. Actual L goal123–133s
has acceleration peak.02289m/s² and speed.009485m/s; those moving peaks are
not a new goal-recovery cost. The original full-route tilt criterion is25deg;
the15deg final-hold rule and I-99 prefix rule have different windows.

**Platform settling is distinct from rotor rest.** Goal shell-rate magnitudes
peak14.6636/7.3391rad/s; final A/B are−14.50855/−.17959rad/s while platform
angular norm is.00022659rad/s. Unloaded A intentionally retains reaction
momentum. No all-DOF-rest, rotor speed/momentum governor, stable handover or
indefinite hardware hold is established. Read the
[separately registered rotor-motion diagnostic](../../../../results/goal_reaction_consistency_20261129/analysis/rotor_motion_stage01/report.json).

**Decision:** after source/physics/primary/independent/media review, retain L as
a promising case-specific research candidate; keep selected native defaults
unchanged. Do not infer
robustness or global adoption from one+0.9rad rough-stress figure-eight recording.

## Video, PDF and final verification

- [Full native N versus L run,133s at2×](../../../../results/goal_reaction_consistency_20261129/publication/full_stage01/eight_N_L_full_2x.mp4)
- [Goal close-up H/K/L,120–133s at1×](../../../../results/goal_reaction_consistency_20261129/publication/completed_stage01/eight_H_K_L_goal_1x.mp4)
- [Five-page findings PDF](../../../../results/goal_reaction_consistency_20261129/analysis/findings_stage01/I105-reaction-rotor-feedback-findings.pdf)
- [Independent report](../../../../results/goal_reaction_consistency_20261129/verification/completed_stage02/report.json)
  and [report comparison](../../../../results/goal_reaction_consistency_20261129/verification/comparison_stage01/report.json).

Independent verification agrees on1454 scalar and302 boolean comparisons plus
ten gate vectors, maximum difference3.55e−15. It newly scores/audits L; N/H/J/K
independent values are reused only after exact artifact/source/window/threshold
checks. The1950 changed private-reference rows begin123.255s. Actual error/−Ke,
raw cache/bank/reference scope, observer count, all79 K/L boundary, actual input
caps and11,000 diagnostic solves/2,200holds pass. Four new private-reference
arithmetic contracts pass; these are not a full repository suite.

Its first reduction fails on an assumed optional info flag that the runner
does not serialize. Preserve that verifier source/output/trace. The correction
uses the exported candidate-boundary flag with the already checked outcome
scope; direct private-reference/error/cache/eligibility arithmetic remains.
No controller, metric, gate or tolerance changes. This outcome-aware verifier
correction closes in completed_stage02; it is not another physical episode.

The reused pressure diagnostic finds1950 nonzero helper rows per shell, with
zero positive-normal-pressure mismatches or>5% mismatches. Read
[its report](../../../../results/goal_reaction_consistency_20261129/verification/free_shell_pressure_completed_stage01/report.json).
This is last-solve pre-command pressure, not absence of every tangential force
or proof of unloading throughout a hold. The report's maximum-helper field is
the mismatch-subset peak; zero for an empty subset does not mean helper off.
K's12 such B rows occur on a different closed-loop trajectory; no unique force
cause or live truth input is claimed.

All1331 full-video and261 goal-video frames decode, with exact recorded clocks/
poses,4-body/111-geometry checks and133s unheld. Display selection precedes L
outcome reads; later source/caption registrations are qualified by their actual
timestamps. Platform angular speed and actual rotor speeds are labelled
separately. Independent encoded-frame review agrees at123.75/133s goal and133s
full. Full/goal movie SHA256 respectively:
`68cf4f7512eab77cd1148752077b0b0b26cef0b8395677c4cda04a792a9fad52` and
`f8c6916d74e83345d4353e041ccc3537e89745bb404350d06a21803c8b96d7e6`.
The findings PDF SHA256 is
`944f5740edbc010797834dd2f47f18f2fb49757c999954b2bf6520a7c09c0826`.

Reproduction inputs and commands are explained in
[the dated reproduction guide](../REPRODUCE.md). No further physical candidate
is run in this investigation. Additional starting phases and command feasibility
must be evaluated before any broader adoption.

## Original approved design and evidence before physics

K adds bounded goal braking, but still fails to stop. Its native LQR keeps
zero shell-speed references while the heading helper needs unloaded shells to
spin and store angular momentum. Test that specific command conflict without
changing the heading gains, actuator caps or contact observer.

## Registered command audit that motivates L

The saved K audit is registered before its own array reads, after K recording.
Native shell-speed references are zero throughout its selected goal window.
The joint-rate part of the LQR opposes the helper on shell A in1949/1949 evaluated
free rows with |helper|>1e−6, and shell B in1764/1806. Observed shell speeds
reach10.675/6.517rad/s. At124s both measured rates are−5.9856rad/s. For each
shell, the own-rate LQR term is+.07624N m, the combined joint-rate block+.06807,
all native LQR+.03538, heading helper−.03670 and actual net−.001322N m, with
no clipping. At125s all native LQR+.05400 nearly opposes helper−.05504; at131s
shell A post-sync+.05732 opposes helper−.05805.

These are same-state command identities, not a force percentage or proof that
removing damping improves the robot. Other native terms, preparation and load
transitions remain. K also has12 sampled goal rows where a commanded inferred-free
shell B has positive actual pressure. Last-solve pressure precedes the new
command and does not establish an entire hold or unique causal responsibility.
The reaction-wheel assumption therefore needs explicit limits.

## Declared L

Compose exact corrected I-104 K: H control-normal filter, bounded goal helper,
its stopped-reference dwell/current-heading latch and all fixed settings.
Only while its goal ramp is nonzero and the same inferred free-shell, positive
load and lever conditions hold, change a **feedback-private** shell-speed
reference:

`r_used = r_native + ramp * (measured_shell_rate - r_native)`

At full ramp the unloaded rotor's speed error becomes zero, allowing it to
spin while body attitude/angular-rate/position feedback remains. The change
affects the relevant LQR columns across all command rows. The stored gain bank
is unchanged, but this is an **effective change to state feedback**, not a
claim that the original LQR stability result still applies.

Preserve outer/raw rolling references, nominal state, reference clock, preview
inputs and the held-reference cache. Native feedback writes `_held.vref` on
touching rows; restore only that new cache entry to the original raw reference
after the private feedback call. Keep the new loads/gain/feedforward unchanged.
When not touching, preserve the existing cache. Select current loads exactly
as native feedback does: current inferred measurement if touching, otherwise
held loads. No simulator pressure, terrain or force sensor enters this rule.

Use the previous brake latch and current control index to obtain the same
ramp without advancing the observer or brake twice. Verify against the later
heading consumer in the same command. Log raw/private/returned references,
cache before/after, actual error/gain, expected LQR delta and all command stages.
Keep heading PD, body balance consumers, source gain bank, feedforward, observer,
geometry, actuator caps and final fade/clipping algorithms unchanged.

The smooth entry is not a bound on total torque or contact handover. Reinstating
rate tracking when a shell loads can create a transient. No shell-speed or
angular-momentum governor, indefinite heading hold or stability proof is added.

## Prospective comparison

One new L133s eight+0.9/yaw158°, original I-91 Gazebo Classic/DART B060,
native gain design, experimental belt caps.60m/s and joint caps[1.5,.6,.6]N m,
5ms control/1ms physics. Reuse sealed corrected K and N/H, with exact source/input
hashes; do not count reused runs again. Capture L122–133s. Preserve K's negative
result and the earlier zero-physics setup failure. Retain the corrected canonical
parent-path preflight in the new runner.

Require all79 K/L fields to match before the first new private-reference or
command effect, and physical/observer/prior-input state through the first changed
applied command's pre-actuation row. Original H moving response and failed
paired0–45s checks remain. Report all12 unchanged I-91 performance criteria,
both used/raw-current-native targets, final2s and full angular norm. Actual
nonzero heading and modified feedback references stay visible. Original
free-heading integrity remains false; validate the declared goal/reaction policy
separately. No threshold relaxation or automatic default/broader promotion.

Fixed reused-N/new-L0–133s2× video(1331frames) and reused-H/K/new-L120–133s1×
video(261frames), with exact clocks, actual goal hold,133s unheld and black
missing-state panels if needed. Source/contracts/protocol/real-parent preflight
and root review precede physical GO. No further candidate physics is authorized
by completion alone.

Local evidence: `results/goal_reaction_consistency_20261129/` and
[registered K command-conflict audit](../../../../results/goal_heading_brake_20261129/analysis/command_conflict_stage01/report.json).

## Prephysics closure

Seven final focused feature contracts pass. Earlier five-pass/two-failure
synthetic-fixture results remain: that fixture changed held loads after feedback,
contradicting the current-measurement rule. Correct it to use coherent inferred
measurements; policy parameters and frozen K/H sources remain unchanged.
The tests verify exact K prefix, actual feedback changes across all command
rows, native raw-cache preservation on touching/dropout, and selector/ramp
agreement at the later heading consumer.

Eighteen unique combined contracts pass(7 feature,8 runner,3 primary), not the
full repository suite. Actual canonical-parent preflight and physics-environment
preflight exit0. Final119-source/124-input protocol SHA256
`54004a17d7c8c5f79c9b6320019bb7d58a736ebaf2f01644e198d7c002957b12`.
Root reviews source/private-cache boundary, unchanged12 performance limits,
baseline reuse and receipts before issuing one L133s physical GO. No concurrent
physics, automatic retry/retune, broader case or default promotion.

Primary and independent reductions may reuse their own closed N/H/J/K metrics
only with exact artifact/source-registration bindings and unchanged windows/
thresholds. They newly score L. Reused baseline scores are labelled and add no
physical or baseline-analysis trial count. The independent reducer does not
import the controller or primary arithmetic. K/L both capture122–133s, but later
states differ; paired-time force reports are not same-state force-cause shares.

## Preserved reading, exact code and reproduction evidence

[Compact evidence](evidence/), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), and [curation receipt](curation_receipt.json)
retain the exact physical source registration, failed independent-schema attempt
and corrected verification, fixed movies, rotor-motion and late inherited-request
audits as distinct stages. The latter diagnostics add no physical cases.

For direct GitHub reading, see the exact tested [L adapter](evidence/analysis/reading_source_snapshots_stage02/results/goal_reaction_consistency_20261129/feature/adapter.py),
[private-reference map](evidence/analysis/reading_source_snapshots_stage02/results/goal_reaction_consistency_20261129/feature/references.py),
and [settings](evidence/analysis/reading_source_snapshots_stage02/results/goal_reaction_consistency_20261129/feature/settings.json).
The same snapshot includes [base K code](evidence/analysis/reading_source_snapshots_stage02/results/goal_heading_brake_20261129/feature/)
and [base H code](evidence/analysis/reading_source_snapshots_stage02/results/gap_coordinated_recovery_20261129/feature/),
with [source/input hash proof and scope](evidence/analysis/reading_source_snapshots_stage02/snapshot_receipt.json).
These relocated plaintext files are read-only learning copies: imports require
the original repository/result paths. Restore original paths from the exact
source archive for runnable code; do not run the relocated copies directly.

The [individual L review ZIP](../../../../results/I105-goal-reaction-consistency-review-20261129.zip)
contains full N/L and goal H/K/L videos, final findings PDF, closed reports and
its dated context snapshot; [member hashes](review_bundle_receipt.json) identify
that copy. The full local archive is
`results/I105-goal-reaction-consistency-full-evidence-20261129.tar.gz`.
Prior individual bundles remain unchanged; the later consolidated reading
bundle carries final global context separately.

Use the preserved result-owned runner and frozen protocol with a new output
campaign to reproduce L. Original I-99 N/H, I-103 J and corrected I-104 K inputs,
terrain assets and the documented simulator environment remain required.
The independent verifier reuses closed baseline values only after exact hash,
window and threshold checks, and directly reduces/audits L. Invoke it with
`--candidate <closed L> --output <new directory>` for a numeric-only repeat;
closed stages are never overwritten. Dense arrays and installed environments
are outside this compact reading copy. Platform settling is separate from
free-rotor spin; this mode has no validated motor-speed/momentum governor or
restart/handover guarantee.
