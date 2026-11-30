# Research presentation notes — 2026-11-29

[Exact-source archives and reproduction commands](REPRODUCE.md) explain which
inputs are tracked, which dense archives are local, and how to repeat numeric
checks or launch a new comparison without overwriting prior evidence.

**Latest I-114: a complete long Mars tour, with honest transient limits.**
[Broad route, results and poster media](mars-long-demonstration/README.md).
The user requests a poster-session loop through many views and supersedes an
unrun12m local route. Final fixedreference is59.1655m over23.4×34.9m of native
Mars terrain: southwestplain, westernrockfield/craterflank, NW/northernterrain
and NEplain finish. Existing native PolylinePath has37straightmovinglegs and
36zero-v/a referencecorners,0.06m/s cruise,1052.595s horizon. The single
continuous simulation completes without a fall and reaches allfive regionends.
Final2s goal0.159mm/XYspeed0.0502mm/s/fullangular0.672deg/s pass the established
settling checks. Whole5cm spatial-bin coverage within15cm is99.86%.

Seven of twelve checks pass. Spatial/timedRMS34.08/47.50mm pass, but sharp
transients fail peakspatial405mm/timed417mm, up-target15.38deg, XYspeed1.175m/s
and50ms3Dacceleration17.74m/s² limits. A600–630s posthoc normal-speed clip is
selected toshow the worstburst honestly; it remains in the fullposter movie.
The final full2×video is8min51s, accompanied by five normal-speed clips and a
three-page route/results PDF. All footage uses recorded Gazebo poses.
Timing near the607.665s NWcorner does not isolate a unique cause. Present
completion/recovery and limitations together, with no controller-fix claim.

Keep original LQR/observer/contactFF/120ms local geometric preparation. An
offline geometric costmap/A* selected the route; it is not an online robot
planner or new terrain sensor. Fullnative3D scenery/map inset and fixednormal
clips support the poster; longerloop is not constrained by the earlier5minute
talk. Retain rejected reference geometries/setup errors, separate planned from
observed regioncoverage and fullrotation settling, and disclose AI assistance.

**Prior I-113: nine native demonstrations, with five full acceptance passes.**
[Straight/S/eight videos on flat, bank and Mars, plots and PDF](baseline-demonstration-suite/README.md).
All nine planned Gazebo/DART episodes complete without falls or retries. The
bank passes all12 criteria on all3 paths; flat straight/S pass. Flat eight stops
38.18mm from goal. Mars straight fails spatial tracking and settling, MarsS
fails settling, and Mars eight reaches its goal closely but keeps rotating
(final2s fullangular maximum4.292deg/s). Arrival, physical completion and settled
motion are separate. This is baseline demonstration, not a new control method.

For a5minute talk, show a bank trajectory as the working example and a normal-
speed Mars goal clip as the limitation. The PDF has all9 traces and criteria;
the videos retain every case and the complete10s holds. Route videos are2×,
goal clips1×. Timed lag differs from lateral departure: flat/bankS timed peak
111mm versus spatial peaks13.59/21.14mm. Fullrotation uses a2.865deg/s tolerance,
not exactly zero spin. Keep the native LQR/observer/feedforward/120ms geometric
preparation; no camera or new prediction model is added.

Scope: one−1rad shaft start, flat/bankyaw0, Mars declaredsite/yaw113deg, same
local paths/time. All50 I109flatstraight arrays reproduce exactly. The later
independent template-cap metadata correction changes no performance metric or
physics; retain original invalid stage and exact-equivalence proof. Earlier
rough-Mars multi-phase/gap failures remain unresolved. Disclose AI assistance
and cite simulator/Mars terrain/tools in the presentation.

**Prior I-112: the proposed planning model fails its accuracy screen.**
[Completed model audit, PDF and reports](bank-model-validation/README.md).
Use the two existing I109 native flat/bank recordings, no new Gazebo episode.
Every fixed start is retained: 2,801 short 5 ms and 281 long 0.5 s forecasts
per map, exact original input holds, no future measured-state/contact reset.
All forecasts complete and all integrity checks pass, but all four conditions
fail dynamic accuracy. Root-velocity RMS error flat/bank is 2.004/1.975 mm/s
at 5 ms and 161.813/214.737 mm/s at 0.5 s; long body-up RMS error is about
16.6 deg. Independent 7,365 scalars and 92 arrays agree. Keep native; do not
use this model for the conditional planner/gain redesign.

Presentation distinction: this private dynamics model is absent from native
LQR/120 ms geometric preview and I111 C/P. Its failure does not establish the
cause of their departures. Current force observation and future motion/contact
prediction are different tests. Small 5 ms pose/up error can coexist with bad
dynamic-increment prediction and a poor longer forecast. All negative results
and setup corrections are retained; no defaults changed.

**Prior I-111: known terrain plus this preview method did not improve tracking.**
[Completed comparison, two videos and four-page PDF](coordinated-terrain-preview/README.md).
Exactly three new 32.5 s bank runs: N original; C shapes current observer tilt
and coordinates angular/rolling references; P adds bounded ideal-map contrast
at nominal t+0.5 s versus t. Lateral peaks are 28.913/43.204/68.303 mm, with
moving geometric RMS 11.242/17.496/28.262 mm. All pass the original 12 absolute
checks in both attitude-target views, including goal arrival and rotation
settling. P lowers acceleration, tilt and angular-speed peaks, but increases
tracking error. Its benefit and relative RMS criteria fail. Keep native.

The presentation lesson is that advance geometry still needs a suitable
dynamic control interface. This particular kinematic coordination/shaping
method failed; it does not establish that cameras cannot help. No camera/SLAM
was simulated. N reproduces all 50 original bank arrays exactly; independent
policy/map/frame checks pass and 3,327 metric comparisons agree. Preserve
failed setup stages and the unsuccessful candidates. No defaults changed.

**I-112 proposal history:** before another preview heuristic, check whether a
small lateral lean/translation model predicts this bank's motion and response
to changed commands. I90's earlier rough-terrain model screen failed; its
result should not be ignored or relabeled as a completed simple-bank test.
If an adequate model were established, an offline balance-and-travel plan could
provide references to the existing LQR. The completed check above fails, so
that conditional implementation does not proceed. The original proposal is
preserved separately from the completed model result. Full-route tracking,
balance and goal/rotation settling remain required for any future controller.

**Prior I-110: bank departure includes early loaded-belt control action.**
[Four-page PDF, aligned timeline and evidence](bank-entry-diagnosis/README.md).
The same three native I109 recordings are diagnosed without new physics or a
controller change. At7s loadedbeltA requests+23.359mm/s, almost entirely LQR
feedback rather than the−.0277mm/s rolling feedforward. Its surface direction
is compatible with downhill translation. At8.72s both belts are zero; that
peak snapshot cannot exclude the earlier action.

Force estimation is accurate in this episode: intervalforce disagreement
.000124N RMS. The body largely follows the lean reference; at the peak target
5.681deg/actual5.880deg. Wheel-center shift from5s−28.883mm decomposes into
wholeCOM−16.188mm andrelative−12.695mm. This identity is not a causal partition.
The useful next question is how balance and travel commands interact through
the transition. Keep native/observer and park cameras; no fix is claimed.
Independent COM/force/timing/frame checks agree, with failed analysis setup
stages preserved. Present observation, mechanism hypotheses and untested fixes
separately. The original I109 acceptance results below remain unchanged.

**I-111 proposal history:** the user reconsidered four-view elevation mapping
for advance balance preparation. The completed ideal-information test above
preceded any new camera work and counted pre-entry motion. I84/I85 and I111
reject specific interfaces, not mapping in general. The original proposal,
fixed protocol and later negative result remain separately recorded.

**Prior I-109: controlled flat/ramp/bank tests favor keeping native.**
[Completed six-case comparison and three videos](simple-terrain-handoff/README.md).
At the user's request, replace the rough Mars map with a flat control, a6deg
longitudinal ramp ending on a raised flat plateau, and a0→6→0deg cross-bank.
Use the same10mm collision mesh,1.2m straight path at.06m/s,−1rad shaft/yaw0,
gains, observer, inferred-contact feedforward,120ms preview and operating caps.
Run native N and I108's B-only smoother S0 enabled from time0, no tuning/retry.

All six32.5s recordings complete; native passes all12 original application
thresholds on all three maps, including the user's final rotation requirement.
Native sideways peaks7.046/6.001/28.913mm are distinct from timed peaks
43.540/31.850/28.939mm. Final2s maximum goal distance is1.387/1.202/.311mm.
S0 passes flat/bank; ramp misses full rotation narrowly at.050770rad/s versus
.05. Its world-Z speed is not the failed quantity. Do not adopt S0.

For presentation, this is evidence that the baseline can recover on gentle,
controlled terrain. The cross-bank's larger sideways peak occurs on shell A
with both belt commands zero, before S0 changes anything. This does not assign
all causes of that transient or exonerate prior belt/shell action. Native B
steps are all below.015m/s, so these runs do not exercise the severe I108 jump
or establish a handoff cure. No clipping occurs. A later motion-band audit is
descriptive; final settling still uses the original fixed30.5–32.5s window.
Independent5025fields agree. Keep native and preserve the older Mars failures.
[Tracked I109 findings PDF](simple-terrain-handoff/evidence/analysis/findings_stage02/I109-simple-terrain-findings.pdf)
and [terrain geometry profiles](simple-terrain-handoff/evidence/analysis/profiles_stage01/terrain_profiles.png)
can be read directly. Exact source and compact evidence are tracked; dense
recordings and the three videos are preserved in the separate local archive.

**Prior I-108: command continuity works; trajectory benefit is small.**
[Full/event videos and completed comparison](belt-handoff-continuity/README.md).
The matched45s native/S straight−1rad pair keeps gains/observer/caps unchanged.
Only final belt B changes after20s using matching, continuous load weighting
and a.015m/s step limit. Actual steps.578787→.015m/s; event path peak151.014→
146.930mm and acceleration4.212→3.622m/s² improve. Final2s goal10.619→18.005mm
worsens despite much lower XY speed. Both fail full rotation; world-Z spin is
worse even though the full angular norm is lower. S11/12original performance
checks pass, but its paired non-worsening goal check fails. Do not adopt.

For the presentation, distinguish **smooth actuator commands** from **good
motion recovery**. This controlled result supports the first, with only a
small departure benefit. It does not prove that belt, terrain or shell action
is innocent. Preserve the native baseline and the unsuccessful/mixed iteration.
Independent510report comparisons agree; full/event videos use fixed windows.
The earlier I-105 single-case figure-eight pass remains valid in its own scope.
[Tracked I108 findings PDF](belt-handoff-continuity/evidence/analysis/findings_stage01/I108-belt-handoff-findings.pdf)
and [world-Z spin qualification](belt-handoff-continuity/evidence/analysis/reading_qualification.md)
are available directly. The selected video/context reading bundle is
`results/I108-belt-handoff-continuity-review-20261129.zip`; dense raw evidence
and exact-source reproduction requirements remain separate.

**I-106/I-107: verified belt steps; faster gap entry remains untested.**
[Gap-speed facts and plot](gap-speed-hypothesis/README.md),
[belt-speed/support/force audit](belt-speed-transition-audit/README.md).
[Tracked four-page belt audit PDF](belt-speed-transition-audit/reading_stage02/I107-belt-speed-transition-audit.pdf)
and [readable native transition plot](belt-speed-transition-audit/native_belt_handoff.png)
can be opened directly from the checkout.
[Independent selected NPZ checks](gap-belt-followup-verification/README.md)
and [evidence/link/archive validation](followup_validation.json) accompany
the new audits. These do not rerun the physical or full repository suites.
[Handoff clarification](belt-speed-transition-audit/reading_stage02/HANDOFF_EXPLANATION.md):
5ms is the update interval;120ms geometric preparation already operates earlier.
The large later step comes from loaded LQR takeover, not shell-radius speed
conversion. A continuous matching-to-balance transition remains a design
question; no new controller or physical comparison accompanies this note.
These are saved-data audits, with zero new physics and no controller/default
change. Belt B steps0→.56049m/s in5ms at20.925s while carrying18.12N; it later
steps.57879→0 at21s as support changes to shell B. The dominant term is the
support-dependent LQR output, not preview blending. During parts of the loaded
transition both compatible belt motion and recorded belt force act toward
departure. A frame showing zero belt force cannot rule out this contribution.
The earlier brief B-LQR-only removal changes peak departure151.01→143.85mm;
it does not isolate all belt action. More direct total-speed intervention and
then a contact-aware smooth-transfer policy remain proposed, not implemented.

At the gap, actual34.99mm/s exceeds desired24.50mm/s at27.9s, then falls below
1mm/s by28.115s around the contact/hold transition. Native torque is not clipped.
All five compared policies have the same approach reference; the earlier torque
boost starts after the stall. Thus neither more approach momentum nor its
recovery cost has been tested. Initial impact/friction/controller effects remain
unseparated. Do not present the gap as fixed or insufficient motor capacity as
established. The existing I-105 case pass below remains scoped to its policy.

**Simulator label erratum:** recorded Gazebo Harmonic(gz-sim8.10.0), DART6.19.5
via gz-physics7.5.0, ODE collision; some older prose incorrectly says Classic.
Closed source/data/reports/bundles remain intact. This is a wording correction.

**Latest physical I-105: one full figure-eight+0.9 case now passes the declared screen.**
[Full video, goal close-up, PDF and source](goal-reaction-consistency/README.md).
[Tracked findings PDF](goal-reaction-consistency/evidence/analysis/findings_stage01/I105-reaction-rotor-feedback-findings.pdf),
[primary report](goal-reaction-consistency/evidence/evaluation/completed_stage01/report.json),
[independent report](goal-reaction-consistency/evidence/verification/completed_stage02/report.json),
and [read-only new-mode code](goal-reaction-consistency/evidence/analysis/reading_source_snapshots_stage02/results/goal_reaction_consistency_20261129/feature/adapter.py)
are available directly from the checkout; large videos remain in the named bundles.
The consolidated shareable reading copy is
`results/gap-and-deviation-progress-I99-I105-20261129.zip`; its final hash/member
receipt is preserved separately as `reading_bundle_receipt.json`. Dense raw
archives remain separate from this reading copy.
The combined candidate keeps H's earlier moving benefit and restores platform
settling2.09s after planned stop. All12 unchanged performance checks pass under
used/raw targets with independent agreement. Final2s goalmax.0487mm and platform
angular norm.000872rad/s; unloaded A still spins14.51rad/s. Retain this as a
case-specific research candidate. Native defaults remain unchanged; large
pre-goal clipped requests, straight departure and other initial phases remain open.

**I-99 improves moving performance; goal settling remains the blocker.**
[Completed comparison and videos](coordinated-gap-recovery/README.md).
Exact G posture transfer plus a separate.2s control normal shared by attitude
and holding feedforward retains early gap escape10.285→2.865s. Full eight+0.9
pathpeak228.55→146.19mm and timedpeak297.67→153.11mm improve; every original
I-91 moving check passes under both used and raw-current-native target views.
Geometric RMS and acceleration worsen within absolute bounds. Final2s goal
45.73mm, XY.252m/s and full angular speed1.578rad/s fail settling. Its paired
prefix also fails three checks; all old I-95 criteria remain visible alongside
the prospectively declared15deg tilt study criterion. H is not adopted.

**I-100 establishes a modest belt-feedback contribution, not a fix.**
[Completed causal probe](belt-feedback-transfer/README.md).
Removing only belt-B feedback during[20.590,21)s reduces straight pathpeak
151.01→143.85mm while upstream references, feedforward and preparation remain.
Later acceleration worsens slightly and full rotation still fails. The timegate
is diagnostic; the result does not isolate all belt/terrain causes.

**I-101 avoids an unnecessary trial; I-102 rejects a different fallback.**
[Equivalent-scope proposal rejected](reference-scope-audit/README.md),
[minimum-violation design](minimum-violation-reference/README.md).
All saved R rows are touching/fade1, so nominal/cache mutation cannot explain
its later jerk in this case. A command-only rewrite would chiefly change
roundoff. I-102 instead changes R's explicit no-feasible-scalar native fallback
to a minimum-normalized-demand scalar, with unchanged feasible behavior.
N/R/M full45s complete with exact historical N/R79-field parity. M fixes R's
acceleration6.740→4.704m/s² but loses tracking68.62→142.80mm and fails final
position/full rotation. An improved instantaneous objective is not a recovery
guarantee. Preserve the rejected result; no default change.

**I-103 completed: goal-mode release worsens the finish.**
[Declared experiment](goal-balance-release/README.md).
After first H activation, low planned speed AND zero acceleration with G
nonshift for.25s trigger a.5s quintic release of the extra.2s control-normal
filter. Then use raw/native balance until reset. One fresh full133s J reuses
sealed N/H; full original I-91 used/raw target and rotation criteria remain.
H already spins at goal with negligible filter separation, so persistent
filtering is a hypothesis for later goal response, not a proven initial cause.
No new heading helper, gains, caps, sensors or estimator. J completes133s with
exact H79-field prefix; final2s goal45.73→103.59mm and angular speed1.578→
2.159rad/s worsen. Both goal criteria still fail. Independent reduction agrees.
Reject J, retain H's moving result and all earlier failed criteria.

**I-104 completed: bounded braking helps rotation but does not stop.**
[Design and explicit base amendment](goal-heading-brake/README.md).
A saved-H geometry audit supports testing existing reaction-shell yaw torque
through inferred unloaded motors. After J's negative result, amend the earlier
conditional J+brake proposal to exact H+brake before any K physics. Latch current
heading at a sustained stopped reference and enter with a.5s ramp, old fixed
P/D/torque/reaction limits. Keep heading free during travel. Actual nonzero
helper ledger means original free-heading integrity is false; check its new
declared scope separately while retaining all12 performance limits unchanged.
The corrected K133s completes; angular-speed RMS.914→.495rad/s improves, while
goal47.82mm, XY.298m/s and angular peak1.390rad/s still fail settling. Both
target views and independent reduction agree. Keep the initial zero-physics
setup error/path-only correction separate. No default adoption.

**I-105 completed: align the unloaded-rotor and goal-heading objectives.**
[Reaction-consistency design](goal-reaction-consistency/README.md).
The LQR still asks unloaded shells for zero speed while the goal helper needs
reaction-wheel spin. At124s all native LQR+.03538N m and helper−.03670N m leave
net−.001322N m per shell. L ramps only the feedback-private free-shell rate
reference toward measured rate, preserving body feedback, raw planning/cache,
observer, heading PD and input caps. It is an effective feedback change, with
no inherited stability, speed/momentum or handover guarantee. Eighteen combined
contracts and actual-parent/environment preflight pass before one L133s GO.
The single L133s completes. All79 K/L fields match before123.255s, with actual
physical/observer/input boundary verified. Independent1454 scalar/302boolean
comparisons and ten gate vectors agree. Full platform settling enters125.09s,
dwell confirmed127.09s, no later exit. Original native-only free-heading integrity
remains false while declared-policy validity passes. Actual free-rotor spin,
old H prefix failures, worse moving RMS and inherited73.655s huge demands remain
visible. No global/default promotion or further physics in this batch.

For a five-minute presentation, emphasize the sequence: native gap protection
can prolong a stall; bounded posture transfer improves escape but harms later
recovery; coordinated balance response improves motion but loses stopping;
adding a heading brake exposes an opposing zero-rotor-speed objective; allowing
unloaded reaction-wheel spin restores stopping in one controlled case. Close
with the unresolved feasible-command and cross-configuration requirements.

Codex assisted with candidate implementation, test orchestration, diagnostics
and draft reports. The user directed the hypotheses, video observations and
acceptance requirements. Present the preserved unsuccessful trials alongside
the improvements; a measured pass or algebraic identity has its stated scope.

**Earlier I-97: torque-only boost has little benefit; I-98 confirms sideways actuation.**
[Combined PDF and gap video](gap-drive-strength/README.md),
[signed command/force audit](sideways-command-audit/README.md).
Two valid45s gap recordings match native all79 fields and preserve source/caps.
The delivered extra torque shortens the stall10.285→10.205s; only the two
benefit checks fail, while nine other paired checks pass. Native feedback
largely counters the extra shaft torque at29/30s. Reject this fixed conservative
pulse; do not generalize to every stronger/longer command or motor capacity.
No full133s arrival/settling or default change is claimed.

I-98 reuses existing N/R straight logs, with no new physics. Body-reference
cross velocity is zero, but opposing shaft/shell rolling targets contribute
±0.875m/s at20.585s. Early nonzero force is shell-only; during later transfers,
belt commands/forces can act toward departure. At20.8s itself the last solve
has zero belt force and shell/body rotation explains current motion. Retain
all1ms force rows including zero-normal tangential rows. Do not claim belt
innocence or causal percentages for belt/terrain from one snapshot.

The original proposed questions and authorization notes are retained below.

**Original I-97 proposal and design approval:**
[Gap command-strength question and straight-event qualification](gap-drive-strength/README.md).
The user suggests insufficient speed/torque at the gap. The existing native
stall is unsaturated; available torque is not fully requested. Higher command
strength and approach momentum remain distinct hypotheses from a higher motor
capacity. Earlier control changes shorten the pause using the same caps but
fail later recovery. The gap remains unresolved.

For the straight departure, the amplified reference burst precedes recorded
belt pressure, but belt loading and commands overlap later in the event.
The demonstrated reference contribution does not exclude belt or terrain
effects. No new physics, numerical reduction, tuned threshold, controller
implementation or acceptance claim accompanies this clarification. I-95/I-96
negative decisions and the selected native baseline remain unchanged.

The user subsequently authorizes I-97's initial bounded torque-boost probe.
Use10% of existing joint torque bounds, rate-error scale.20rad/s, .5s rise,
1s activity/.5s return and one observable-stall attempt per reset. Retain
native posture/estimator hold/gains and actuator caps. Freeze exact source and
criteria before matched native/E physics; prefix45s alone is not goal acceptance.

**Original I-98 proposal: a separate read-only audit.**
[Sideways commands, measured motion and contact forces](sideways-command-audit/README.md).
Check the user's belt/shell hypothesis directly; a high-level path reference
does not exclude lateral individual-drive or balance commands. No result or
force-level causal attribution is assumed at registration.
