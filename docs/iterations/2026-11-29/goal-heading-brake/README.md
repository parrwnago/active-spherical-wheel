# I-104 — bounded platform braking after planned motion stops

**Status: completed, independently checked and published in PDF/video;
goal requirements still fail. K is not adopted.**

## Completed physical outcome

K completes133s/26,601 states with exit0 and no physical failure. All79 H/K
fields match before first nonzero helper/request/applied command123.255s;
physical/observer/previous input still match on that pre-actuation row.
First changed state is123.260s. The initial zero-step setup launch is separate:
two process attempts produce one scientific physical episode.

| Goal metric | H | K goal brake |
|---|---:|---:|
| Final2s total angular-speed RMS, rad/s | .914 | .495 |
| Final2s total angular-speed peak, rad/s | 1.578 | 1.390 |
| Final2s XY speed maximum, m/s | .25223 | .29797 |
| Final2s goal distance maximum, mm | 45.73 | 47.82 |
| Final sample goal distance, mm | 45.73 | 47.82 |

Rotation improves but does not settle; final instantaneous angular speed is
about.584rad/s. Position/speed/balance also fail. Both used/raw views still
fail exactly the two goal performance checks; all earlier moving criteria and
path/timed peaks146.19/153.11mm remain H. The declared policy is valid, while
original native-only free-heading integrity is truthfully false. **K is not
accepted or adopted.** No stopping limit changes.

The corrected667-file campaign seal SHA256 is
`4a60bb053a12cb2d31fc1a867ec1547c4a27c51d38db496949079f4abe1fa43f`;
[primary report](../../../../results/goal_heading_brake_20261129/evaluation/completed_stage01/report.json)
SHA`58e82ef6765fb46d7e2d7d9b36a1e3c3fd0a20148f1689d4ce202417e62e8967`.
Its11,000 diagnostic solves/2,200 held intervals have zero failed input checks.

A separately registered saved-K audit demonstrates opposing commands: at124s
native LQR+.03538N m and heading−.03670N m leave net−.001322N m per shell,
while the native reference is zero and measured shell speed−5.9856rad/s.
This motivates [I-105's explicitly declared reaction mode](../goal-reaction-consistency/README.md).
It is not proof that removing velocity feedback is safe or sufficient.

## Completed evidence and independent qualification

- [Full N/K133s comparison,2×](../../../../results/goal_heading_brake_20261129/publication/full_stage01/eight_N_K_full_2x.mp4)
- [H/J/K120–133s goal comparison,1×](../../../../results/goal_heading_brake_20261129/publication/completed_stage01/eight_H_J_K_goal_1x.mp4)
- [Findings PDF with command-conflict explanation](../../../../results/goal_heading_brake_20261129/analysis/findings_stage01/I104-goal-heading-brake-findings.pdf)
- [Independent report](../../../../results/goal_heading_brake_20261129/verification/completed_stage02/report.json),
  [comparison](../../../../results/goal_heading_brake_20261129/verification/comparison_stage01/report.json),
  [same-state command audit](../../../../results/goal_heading_brake_20261129/analysis/command_conflict_stage01/report.json).

Independent reduction agrees on1174 scalars,244 booleans and eight gate vectors,
maximum difference3.55e−15. It reconstructs H filtering/support/target, goal
latch123.25s/first command123.255s, actual heading ledger(error<=3.61e−16),
caps/reaction budget, all79 prefix/physical boundary and11,000 solves/2,200holds.
Final independent contracts number six, not a full repository suite. Its initial
run fails only an overly strict ramp roundoff comparison:1.1102e−15 exceeds
1e−15. Preserve its source/registration/trace; corrected verifier stage03 uses
1e−13 only for that comparison, with torque/metric/gate/data/controller unchanged.
It closes in completed_stage02. This is a post-recording verifier correction,
not a second physics run or threshold tuning.

All1331 full and261 goal frames decode, exact recorded poses/clocks and4-body/
111-geometry checks pass;133s is unheld. Full/goal SHA256 respectively
`37ef8f58038be83d464652e0c20f3e07f243b45cfd1091a4b46062da64f0f0b6` and
`b85f03b5c6caf151309a468dd415af530a01339af0b71cec1c4bf1a4e88c32aa`.
The five-page PDF SHA256 is
`d174d8bffa456179ce20f6aafb6b65a6087c4b3c248bf7ee804bc725c99d76d0`.
Separate encoded-frame review agrees at123.75/133s. Inactive helper-error0
on H/J/N panels means helper off; it is not a claim that native yaw error is0.

The preregistered pressure diagnostic finds no positive last-solve pressure on
shell A's1950 nonzero helper rows. Shell B has1807 such rows;12 have pressure
>5% of actual total, sampled held exposure.060s, at noncontinuous times132.025–
132.625s(max22.303N, helper.075N m). Read
[the pressure report](../../../../results/goal_heading_brake_20261129/verification/free_shell_pressure_completed_stage01/report.json).
This is evaluation-only simulator pressure at the pre-command state, not proof
of load over every hold or unique causal responsibility. No live sensor/truth
or acceptance gate changes. Smooth entry also does not smooth later eligibility
or free-mask switches; the helper has no speed/momentum governor.

## Original approved proposal and prephysics scope

H improves the moving route but does not settle. J's attempt to remove H's
additional control-normal filter makes stopping worse. Preserve the better H
moving and balance policy, then test one additional goal-only reaction torque.
LQR already feeds back angular rate; this experiment supplies a separate,
explicit bounded yaw correction through inferred unloaded hemisphere motors.
It does not presume that free heading is the sole cause of every deviation.

## Proposal history and evidence before implementation

Before reading J outcomes, root proposes a conditional J+goal-brake trial if
J fails required settling. A registered read-only H123.25–133s audit finds all
1951 rows satisfy the existing inferred unloaded-shell and |vertical lever|>=.12
conditions. Reconstructed carrier |axis-z| is.880–.999. With old helper limits,
direct reaction yaw capacity is.0926–.1498N m versus damping-only demand
.0209–.0850N m. At123.25s both shells are inferred unloaded and body world-z
rate is−.489rad/s; available reaction proxy.1491N m exceeds.0293N m demand.
This is geometry and direct reaction capacity, not net closed-loop authority,
motor headroom, stability or a prediction of stopping. Recorded H shell speeds
reach5.98/5.45rad/s; this helper has no angular-momentum/speed governor and
does not establish indefinite heading hold.

After J worsens stopping, **amend the prospective base before any K physics**
from J to exact H. Retain the original proposal, J's negative outcome and this
amendment. Do not stack a newly rejected normal-release policy into the brake
trial or pretend the base was unchanged from the first proposal.

## Declared K

Compose exact frozen I-99 H, retaining its.2s control-normal filter throughout.
After H first activates, require planned XY speed<=.005m/s AND acceleration
<=1e−12m/s² AND G nonshift for.25s of elapsed control intervals. Latch the
current platform heading at dwell completion. Enter the helper with a.5s
quintic ramp, using the previously tested fixed settings: P=.2, D=.06,
wrapped proportional error capped at.5rad, world-z angular-rate target0,
motor torque limit.15N m and horizontal reaction budget.05N m. Use the existing
inferred shell-load<=5% and minimum lever.12 eligibility rules, additionally
requiring positive inferred total load. The.15N m limit bounds the sum of
helper shell-torque magnitudes; physical motor caps remain unchanged. No terrain,
solver contacts or new sensor enters the command. This goal policy remains
latched until explicit controller reset; it is not a generic stop/resume mode.

Do not mutate native initial-heading state. Keep a separate goal heading and
truthful heading-command/target/actual-rate/eligibility/ramp ledger, before
native fade and hard clipping. H targets, normal/observer/rolling/gains/preview,
all motion references and actuator caps remain unchanged. The roll budget
bounds the helper reaction, not total balance effort or acceleration. No new
heading command acts during the moving trajectory.

## Prospective comparison and evidence boundary

One fresh K133s eight+0.9/yaw158°, original I-91 Gazebo Classic/DART B060,
native gain design, experimental belt operating caps.60m/s and joint caps
[1.5,.6,.6]N m,5/1ms. Reuse sealed I-99 N/H and I-103 J with hashes, not new
episodes. Capture K122–133s. Require all79 original fields equal H before the
first helper effect and recorded physical/observer/prior-input state equal
through that first command's pre-actuation row. Original H0–45s failed paired
gates remain unchanged; no retroactive acceptance.

Report all12 original I-91 **performance** criteria with unchanged thresholds,
under used and raw-current-native targets, including final2s and full platform
angular norm. Original integrity `free_heading` must truthfully be false once
the helper acts. Show the original integrity vector separately, plus explicitly
verified declared goal-policy validity; never replace an actual nonzero heading
ledger with zeros or claim identical free-heading-native evidence. Extend
result-owned I-76/I-91 guards openly for this declared policy before freeze.
No physical GO before source/contracts/protocol/preflight and root review.
No automatic broader campaign or default promotion from one successful case.

Fixed H/J/K120–133s1× movie includes the actual123–133s hold,133s unheld,
reused H/J labels and no fabricated post-stop poses. Preserve the separate
I-103 N/H/J movie and unsuccessful J result.
Before any valid K physics or outcome reads, prospectively add a complete
reused-N/new-K0–133s2× movie(1331frames) to show the whole candidate directly.
Retain the original selection and path-only correction; selection_stage03
adds this full movie without changing the261-frame goal cut.

Local evidence: `results/goal_heading_brake_20261129/` and
[saved-H geometry audit](../../../../results/goal_heading_feasibility_20261129/analysis/completed_stage01/report.json).

## Implementation and prephysics receipt

Ten final focused feature contracts pass; an earlier overlapping run has nine
passes and one synthetic-fixture failure, preserved. The fixture's near-vertical
axis prevented prior G activation; correcting its pre-goal rim geometry exercises
the intended goal policy without changing policy parameters. Native heading
error/diagnostics remain exact H through zero ramp; active rows show actual
goal error, with native error and initial reference retained separately.

Result-owned parent changes are limited to default-deny goal authorization and
diagnostic hooks. All actual command ledgers remain visible. Postflight must
require earliest changed original79 field to equal first nonzero heading stage,
and physical/observer/previous-input equality through the first changed applied
command's pre-actuation row. No diagnostic-only early switch may satisfy parity.

Twenty unique combined contracts pass(10 feature,7 runner,3 primary), not the
full repository suite. Physics-environment preflight exits0. Final protocol
117sources/113inputs SHA256
`fa492ffc76ed1f1499321f281e78f644d56427f7e852aa5b3103ab2f2b7262aa`.
Independent arithmetic has five separate contracts and its own preregistration;
display selection/source are also registered before K outcome reads. Root
reviews final source/criteria/preflight before authorizing one detached K133s.
No concurrent physics, automatic retune/retry, broader launch or default change.

## First launch setup failure, retained

Stage01 exits1 before any workspace/plant creation. The copied parent resolves
its registration route using a module-relative `BASE`, which points to the new
result root and lacks `runtime/route.py`. Counts and feature rows are empty;
there is no precision, rollout, substep trace or physical outcome. Do not count
this as a scientific trajectory or a negative controller result.

Preserve stage01 protocol/source, exit/trace and empty-data receipts. Correct
only the parent registration path to the original frozen reference root, add a
contract exercising the real parent-preflight path, and include that check in
preflight-only. Freeze stage02 and request a new physical GO. Policy parameters
and controller sources remain unchanged; no silent retry or overwrite.

## Path-only correction and renewed physical GO

The failed setup is sealed132files SHA256
`3c2a64f96094e220c4168cdfb89306607d452c32d80b73ce32c32c32350927b3`.
Stage02 uses the explicit canonical I-76 parent `BASE` in both preflight and
runtime. The added contract executes the forked parent's real preflight and
18-case route registry. Twenty-one final unique contracts pass(10 feature,
8 runner,3 primary), overlapping the earlier20; do not add those counts.
Physics-environment preflight exits0. Controller mathematics, feature parameters,
parent goal guards and evaluator remain unchanged.

Final117-source/113-input protocol SHA256
`678142e5d6c0cdaa0019dce4c66d2ac7b9cc2730ff731bfe3260ea770a5b84e3`.
Root reviews the path correction and actual preflight before authorizing one
fresh output at `campaign_stage02/eight_p090_K`. Stage01 remains an intended
launch source with zero physical steps, not the source of a completed trial.
Full-movie amendment SHA256
`b85402b5f6cb108a768397ea5c13cf49659f15e919ef4d900b464469ebffcff3`
is registered before the valid K recording. No further automatic retry/retune.

## Preserved reading and reproduction evidence

[Compact evidence](evidence/), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), and [curation receipt](curation_receipt.json)
retain all intended/final source stages, failed setup and independent-verifier
roundoff correction separately. The source manifest identifies stage01 as a
zero-physics intended launch and stage02 as the actual completed K episode.
The saved-H authority and registered command-conflict audits are analysis only,
not extra physical cases. The [portable K review ZIP](../../../../results/I104-goal-heading-brake-review-20261129.zip)
contains full N/K and goal H/J/K clips, final findings PDF and numeric reports;
[member hashes](review_bundle_receipt.json) bind that reading copy.
The separate full local archive is
`results/I104-goal-heading-brake-full-evidence-20261129.tar.gz`.

Use the result-owned `runner/run_case.py` CLI and actual stage02 protocol with a
new campaign directory for physical reproduction; original I-99 N/H and I-103 J
comparators, terrain assets and the simulator environment remain required.
For numeric-only repetition, invoke the preserved independent verifier with
`--candidate <closed K> --output <new directory>`. Its current source records
the verification-only roundoff correction; original failed source/output stages
remain immutable. Reused episodes are not additional trials. This compact
reading copy omits dense arrays and installed environments; consult the raw
archive and source manifest before reproduction.
