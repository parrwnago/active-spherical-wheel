# Active spherical wheel: standalone context for another ChatGPT

**Revision 46 — 30 November 2026, through completed I-115 contact-view media.** The selected controller
architecture remains the original native N. The 0.30 m/s belt-cap setup is the
reference baseline; I-82's 0.60 m/s operating-cap variant is the leading
experimental capacity setting after passing the current case's comparison.
Original configuration, LQR gain design and repository defaults remain unchanged.
This is a study and discussion
document, not a claim that every retained experiment is part of the operating
controller. It is intended to remain useful without access to the repository.

**Latest visualization I-115: an underside view of the saved Mars run.**
The map panel becomes a body-fixed robot underside diagram with saved actual
simulator load centroids, the saved observer equivalent point and reconstructed
native geometric-preview candidates. This adds no physics or controller change.
Gold solid outlines mean predicted-exposed supports; dashed gold means active
near-edge preparation that is still not exposed. PREP is a command blend, not
contact probability. Each patch chooses its own future time within120ms; the
native algorithm uses constant current velocity and the estimated local plane.
Future candidates are mapped through patch-local coordinates onto the current
patch pose for display, not presented as future loaded-contact truth.

At607.6s actual beltA load14.48N and inferred shellA load17.31N coexist with
only1.47mm equivalent-point separation. This is a recorded example of point
location versus drive assignment, not causal proof for the later burst.
Reconstruction/frame checks pass; those checks do not measure estimator or
forecast accuracy. Section57 explains the field meanings, clock and mapping.

**Latest I-114: the broad Mars tour completes and settles, with harsh transients.**
The user rejects the initially prepared12m route as too local. The final fixed
reference travels59.1655m across23.4×34.9m of the native47m yard, from the
southwest through western/crater-flank/NW/northern regions to the NEplain.
It uses existing native PolylinePath,37movingstraightlegs and36smooth reference
corner stops, cruise0.06m/s, initialyaw60.2551deg/shaft−1rad/freeheading.
The full1052.595s completes without a fall. Allfive plannedregions have observed
near-end samples;99.86% of5cm routebins have recordedXY within15cm. Final2s
goalmax0.159mm/XYspeed0.0502mm/s/fullangular0.672deg/s meet our settling
tolerances. This is not exactly zero rotation. Poster footage retains all motion.

Overall7/12 checks pass. Moving spatial/timedRMS34.08/47.50mm pass, but peak
spatial/timed departures405/417mm, target-up error15.38deg, XYspeed1.175m/s and
50ms3Dacceleration17.74m/s² fail their limits. A burst near607.7s/NWcorner is a
timing association, not a proven cause. Native feedback remains unchanged; this
single demonstration does not establish general terrain robustness or a fix.

Native LQR/momentum observer/inferred-contact feedforward/120ms local geometric
preparation remain unchanged, with0.6m/s live belt limits and0.3m/s design
templates/original gains. A geometric costmap/A* was used OFFLINE to select the
fixed route; it does not give the controller an online terrain map or future
contact information. Camera scenery and map inset are display-only. Earlier
12m plans and rejected spline/rounding stages remain preserved, with zero
physical attempts on them. Section56 explains the new scope and method.

**Prior I-113: nine new native demonstrations, five full acceptance passes.**
Straight, S and figure-eight paths run on flat ground, the simple bank and the
actual Mars DEM. All nine finish without a fall or retry; the flat-straight lead
reproduces all50 I109 arrays exactly. Bank passes all12 checks on all3 routes.
Flat straight/S pass, but flat eight stops38.18mm from goal. Mars straight fails
spatial tracking and settling; MarsS fails settling; Mars eight reaches within
0.44mm over the final2s but keeps rotating at up to4.292deg/s. Do not equate
arrival with settled motion. No controller, observer, gain or preview changes.

Three full3terrain route videos at2×, three complete10s goal clips at1× and
a four-page plots/results PDF retain every outcome. Same local shapes/clock,
one shaft phase−1rad; Mars uses a different declared worldsite/yaw113deg, flat/
bankyaw0. This is demonstration evidence, not a terrain-only causal comparison
or a general off-road/gap fix. Section55 explains metrics, scope and the
preserved independent-template-metadata correction. Keep native and present
both working cases and limitations.

**Prior I-112: the separate planning predictor fails on flat and bank logs.**
Reusing the closed I109 native recordings, the unchanged current-estimated-plane
MuJoCo predictor replays exact recorded 5 ms inputs at every start from 5–19 s.
There are 2,801 short 5 ms and 281 long 0.5 s forecasts per map, with no future
measured-state/contact corrections inside a forecast. Every forecast completes;
all input/frame/model/source checks pass. All four conditions fail prospective
dynamic-accuracy criteria, with adequate excitation. No new Gazebo episode.

Root-velocity RMS errors flat/bank: 2.004/1.975 mm/s at 5 ms versus allowed
0.434/0.521; at 0.5 s, 161.813/214.737 mm/s versus allowed 5.662/5.219.
Long body-up RMS error is 16.556/16.675 deg. Independent reductions agree on
7,365 scalar comparisons and 92 signal arrays. Stop planning/gain redesign
under this model; keep native. Section 54 explains the method and scope.

This private dynamics predictor is absent from native LQR's 120 ms geometric
drive preview and I111's C/P reference methods. Its failure does not itself
explain their tracking deviations. Accurate current-wrench estimation and
accurate future contact dynamics are different capabilities. Flat-ground
failure shows changing terrain is not required for this forecast mismatch;
the respective roles of contact representation, calibration and solver/model
differences remain unresolved. No model-aware controller improvement is claimed.

**Prior I-111: ideal terrain preview made motion smoother but tracking worse.**
Three fresh 32.5 s Gazebo Harmonic/DART bank runs compare original N, C with
shaped current tilt and coordinated angular/rolling references, and P with
the same method plus a bounded ideal-map 0.5 s future-minus-current tilt
contrast. N reproduces all 50 I109 arrays exactly. All three pass the original
12 absolute checks in both used-target and same-state raw-native-target views,
including goal arrival and final full-platform rotation settling.

Lateral peaks N/C/P are 28.913/43.204/68.303 mm; moving geometric RMS is
11.242/17.496/28.262 mm. P lowers peak acceleration, tilt and angular speed,
but fails both the improvement criterion and relative RMS tracking guards.
C also regresses. Keep native; do not adopt either candidate or build cameras
on this evidence. Independent policy/map/frame checks pass, and 3,327 metric
comparisons agree. One fixed reference method failed; this does not disprove
terrain mapping generally or show the native excursion is unavoidable.
Section 53 gives the policy, evidence and limits. No core/default/gain change.

**Prior I-110: the bank transient includes early commanded belt motion.**
Saved-data diagnosis of all3native I109 cases, no new physics/controller/sensor.
At7s loadedbeltA requests+23.359mm/s versusrolling-only−.0277mm/s. Its surface
direction corresponds to about−23.356mm/s downhill rootY motion under a
translation-only rolling interpretation; LQRfeedback dominates. InferredAload
18.247N andpreceding5ms physicalmean18.248N are separately verified. At the
later8.72s peak bothbelts0/correctshellA, so thatframe cannot exclude the earlier
loadedbelt action. This is not proof the balancing action was unnecessary or
the unique cause of29mm. State/precedingforce at7s precede the newlyissuedinput.

The observer matches physical intervalforce closely: bankfocus5–13s RMS
.000124N; filteredphysical/observerintrinsicnormal difference.00235deg RMS.
Atpeak desiredlean5.681deg/actual5.880deg, fulluptrackingerror.203deg. From5s,
wheelcenterYshift−28.883mm = COM−16.188mm +relative−12.695mm; this is an identity,
not causal percentages. The robot translates and reorients while largely
following its balance reference. All normal/holding/rolling/load reconstruction
checks pass; no clipping. Independent analytic/MuJoCo kinematics and selected
force/frame/command checks agree. Section52 explains the timing and limits.
I110 retained LQR/momentumobserver/feedforward and parked cameras. Its proposed
coordinated balance/rolling experiment is now completed and rejected in I111.

**Prior I-109: the native baseline passes three simple controlled maps.**
Six fresh32.5s Gazebo Harmonic/DART recordings compare native N and I108's
B-only smoother S0 enabled from time0 on flat, uphill ramp and cross-bank.
All use the same1.2m straight+x reference at.06m/s, shaft−1rad/yaw0/free
heading, unchanged gains/observer/feedforward/120ms geometric preview and
.6m/s operating belt caps. The6deg ramp ends on raised flat ground; the bank
has0→6→0deg cross-slope with a level centerline. All three use the same10mm
physical-mesh resolution; no terrain map or solver contact enters control.

All six complete and traverse their section; native passes all12 application
checks on all three maps, including final2s platform rotation. Native peak
sideways departure is7.046/6.001/28.913mm (flat/ramp/bank); corresponding timed
peaks43.540/31.850/28.939mm include along-clock error. Final2s goal maxima
are1.387/1.202/.311mm. S0 passes flat/bank but narrowly fails ramp full rotation:
.050770rad/s versus.05, despite a small1.248mm final2s goal maximum. This is
full angular norm, not yaw spin. Keep native; no default promotion.

The bank peak occurs with shell-A/rim support and both current/previous belt
commands zero, before any N/S0 input or physical difference. This does not
identify all earlier controller/terrain causes. All three shared timed peaks
precede B's modification/effect. Native B steps are only.00522/.00573/.01175m/s,
below S0's.015 bound: these gentle maps do not reproduce or test suppression
of the old.579m/s jump. No clipping occurs. A later descriptive motion-band
audit finds recovery after the exit-center station, but it excludes timed
position catch-up/full rotation and is not a new acceptance gate. Independent
5025report fields agree. Section51 and its linked report/videos retain scope,
source/setup corrections and limitations. Old Mars gap/deviation remain open.

**Prior I-108 tests the user's smooth belt-handoff idea.** Two fresh45s
straight−1rad cases complete with exact native baseline and pre-intervention
histories. Only belt B changes after20s: reuse measured-state matching, blend
toward loaded native feedback with a120ms bounded load weight, and limit actual
total speed change to.015m/s per5ms. All other control laws, observer and gains
remain native. This is an opt-in diagnostic, not a default change.

Belt speed steps shrink.578787→.015m/s, but event path peak improves only
151.014→146.930mm. Event acceleration improves4.212→3.622m/s². Final2s XY
speed46.562→2.350mm/s improves, while goal distance10.619→18.005mm worsens,
failing the frozen paired non-worsening check. S passes11/12original performance
checks versus N9/12; **both still fail full-platform rotation settling**.
Total angular-speed maximum improves.29609→.11437rad/s, but world-Z spin
worsens.04764→.11366rad/s. Do not call that improved yaw settling.
Keep native defaults; preserve this setting as a completed negative/mixed
experiment. Independent510report comparisons agree. Section50 gives the policy,
scope and limitations; gap faster entry and total-belt blackout remain untested.

**Latest audit: the user's abrupt belt-speed observation is confirmed.**
In the existing straight −1rad run, belt B goes from0 to.56049m/s in one5ms
control step at20.925s, while actual/inferred belt load is18.12/18.36N.
At21s it goes from.57879m/s to zero as support changes to shell B. The large
steps are mainly support-dependent LQR output, with zero preview blending at
these rows. Loaded belt commands and sampled forces act toward the departure
side during parts of this transition. This verifies sideways belt action and
nonsmooth output, not a unique cause or an amount of departure attributable to
the belt. I-100 removed only one feedback branch briefly; it was not an all-belt
counterfactual. See section49 and the new audit plots.

**Faster gap entry remains a plausible, untested hypothesis.** At27.9s native
already moves34.99mm/s against a24.50mm/s target, then slows below1mm/s by28.115s.
The stall is unsaturated; earlier extra torque starts after it is stuck and is
largely countered by balance feedback. All five compared policies had exactly
the same planned path/speed. They did not test greater approach momentum.
Contact impact, friction and controller action are not separated as causes of
the initial arrest. Sections48–49 record zero new physics or default changes.

**Simulator-name correction:** the recorded backend is Gazebo Harmonic
(gz-sim8.10.0), DART6.19.5 via gz-physics7.5.0, with ODE collision detection.
Some older prose incorrectly called it Gazebo Classic. Preserve those closed
artifacts as history; this label correction changes no data or experiment.

**I-99 is a promising moving-response candidate, not an accepted controller.**
Keep the exact G gap posture maneuver; condition only the normal used by desired
attitude and holding feedforward with a separate.2s filter after first activation.
Raw observer/contact estimate, gains, rolling records and120ms preview remain
native. N133/G45/H133 all complete with exact historical N/G79-field parity.
H retains gap escape10.285→2.865s and passes every original I-91 full moving
check, including pathpeak228.55→146.19mm and timedpeak297.67→153.11mm. Its
geometric RMS and acceleration worsen within absolute bounds. Final2s goal
45.73mm, XY.252m/s and full angular speed1.578rad/s fail settling. Its old
paired prefix also fails three checks; a prospectively changed15deg tilt study
criterion never erases the old tilt failure. Both used and raw-current-native
attitude views are reported. No default adoption.

**I-100 shows a modest belt-feedback contribution; I-102 fails a different
reference-limit objective.** Removing only belt-B LQR feedback during the
straight transfer20.590–21s reduces pathpeak151.01→143.85mm; upstream reference
burst remains, and full rotation still fails. It is a time-gated causal probe.
I-101 rejects an equivalent command-scope rewrite without new physics. I-102
instead minimizes instantaneous normalized command violation when no scalar
travel reference can satisfy the current command box. N/R/M full45s complete,
historical N/R79fields match. M reduces R acceleration6.740→4.704m/s² but loses
R tracking68.62→142.80mm and still fails final position/speed/full rotation.
The lower optimization value is not a physical recovery guarantee. Keep N.

**I-103 rejects goal-mode filter release.** H's
extra G lean is zero at the goal, but its control-normal filter remains active.
After a sustained stopped reference (low planned speed AND zero acceleration),
J smoothly releases that extra filter. Its early moving trajectory matches H
all79 fields; final2s goal error45.73→103.59mm and full angular speed1.578→
2.159rad/s worsen. Reject J. Removing this control filter does not restore
stopping and does not replace or improve the contact observer.

**I-104 supplies bounded goal braking but still fails to stop.**
Retain exact H, latch the current heading at a stopped reference and enter the
existing bounded reaction-shell helper smoothly. No heading command along the
path, no J release, no observer/gain-bank/cap changes. K's final2s angular-speed
RMS.914→.495rad/s improves, but goal47.82mm, XY.298m/s and angular peak1.390rad/s
still fail settling. Declared policy is valid; original free-heading integrity
is truthfully false. Preserve the negative result and initial zero-physics
setup error/path-only correction. All12 performance limits remain unchanged.

**I-105 resolves the stopping regression in one declared case.**
The helper needs unloaded shells to spin as reaction wheels, but native LQR
still tracks zero shell speed. At124s, per shell all native LQR+.03538N m and
helper−.03670N m leave net−.001322N m. L only ramps feedback-private unloaded
shell-rate references toward measured rates during the same goal mode, preserving
raw planning/cache references and body feedback. This effectively attenuates
selected state-feedback columns; it does not inherit a global LQR stability
proof. One full133s eight+0.9 recording passes all12 unchanged performance checks
under both used and raw-current-native targets, with independent agreement.
Platform settling starts2.09s after planned stop; final2s goalmax.0487mm,
XY.0358mm/s and platform angular norm.000872rad/s. Unloaded A still spins
−14.509rad/s. This is platform settling, not rest of every joint.

The moving benefit comes from earlier G/H: gap pause10.285→2.865s and pathpeak
228.55→146.19mm. Moving RMS32.76→38.43mm worsens. L itself changes only the
goal. **Large pre-goal demands remain infeasible:** at73.655s shaft/shell-A
requests−188.947/+238.200N m are clipped to−1.5/+.6N m. The straight departure,
other initial phases, finite rotor momentum and contact handover remain open.
Retain L as a case-specific research candidate, with original defaults unchanged.
Sections43–47 explain the scope and the preserved failures.

The preceding physical experiment, **I-97**, rejects a fixed conservative torque-only
gap pulse for insufficient benefit: stall10.285→10.205s, two benefit checks fail,
nine other paired checks pass. The extra is delivered; native balance feedback
largely counters it (at29s shaftextra+.118Nm vsnativechange−.125Nm). This does
not test every stronger/longer pulse, faster approach or a new motor. No new
controller/default adoption; full133s stopping is not tested by this45sprefix.

The latest saved-data audit, **I-98**, confirms that path-aligned desired body
velocity does not exclude lateral individual-drive action. At20.585s shaft/
shellB targets have opposite±.875m/s compatible cross components. Early force
is on shellB; later belt commands/forces act toward departure. The20.8lastsolve
itself is shell-supported with zero belt force, illustrating why a snapshot
cannot represent the whole transition. Simulator force integrals are not
actuator-cause percentages. Sections41/42 retain evidence, timing and limits.
Both requested gap/deviation fixes remain unresolved; native remains selected.

The preceding experiment, **I-96**, rejects a simple shell-gain branch restriction.
On the full133s eight+.9 route, native reproduces all79 originalfields. Changing
only the declared lookup in[101.8,104.2) worsens eventpathpeak228.549→235.000mm,
nativeup10.237→10.782° and50msacceleration6.971→8.982m/s², adding a new strict
acceleration failure. Final rotation improves, but both arms already settle in
this case. Both fail the fullroute screen. A directreaction sign proxy is not a
stabilityproof, and this matrix restriction changes more than one roll entry.
The source/evidence preserve an unscorable interrupted S attempt and exact-source
S-only repeat. Section40 explains scope. No defaultchange or robustfixforboth
gap/deviation has been established.

The preceding experiment, **I-95**, implements two opt-in candidates in
separate matched pairs, four45s Gazebo/DART runs. Both fail their preregistered
continuation screens. G retains native rim-normal protection and adds bounded
posture transfer: sampled stall10.285→2.815s and timedpeak227.313→83.436mm,
but later tilt/acceleration/rotation/clipping/45s error regress. R scales travel
joint-rate references using current LQR gain/headroom: straight−1 pathpeak
151.014→68.622mm and arrival improve, but acceleration4.613→6.740m/s².
Final2s rotation4.701°/s still exceeds2.865°/s. Baseline/defaults unchanged;
do not combine or enable these candidates. Section39 preserves the mechanisms,
failed gates and chronology. I-96 is a separate registered gain-branch probe,
not yet an adopted controller.

The preceding experiment, **I-94**, gives causal evidence that the native
low-speed two-rim normal hold prolongs the gap pause while travel is requested.
One45s native/release pair keeps all other algorithms/limits fixed; native
reproduces all79 I-91prefix fields. Pause10.285→1.155s and25–40s timedpeak
227.31→38.85mm improve, while tilt, later acceleration/rotation, clipping and
45s timederror regress. This is a mechanism probe, not an adopted controller
or full133s acceptance. A bounded explicit support-transfer maneuver is proposed,
not implemented. Section38 preserves the causal scope and all tradeoffs.

**I-93 remains a proposed addition, not a completed test:** the user suggests
per-belt force sensing to verify support. It could constrain contact records
used by feedforward, gain weights and handover while retaining the observer
and unloaded-drive preparation. No sensor is modeled or implemented; a sensor
under the shared carrier would not automatically distinguish belt and shell
loads. It would not fix every I-92 mechanism. See section 37 for the proposed
ideal-information diagnostic and explicit limits.

The latest completed audit, **I-92**, checks four user-observed video moments from sealed
I-91 logs without new physics or controller changes. The +0.9 eight really
pauses on both equatorial rims for28.115–38.400s, with good contact estimation.
Late-eight+.3/+.9 first lose lean tracking on a shell; at103.9s physical pressure
is shell-only although inferred labels name belts. Later switching and clipped
LQR belt feedback are real, but isolated belt-force causation is unproved.
Straight phases differ: −1 shares the old causally investigated reference burst,
+.3 is already recovering in supplied frames, and+.9 departs on shell before
belt transfer without a comparable singularity. Its loaded-belt motion at22.4s
is toward the path. Section36 explains the evidence and limits; do not blame
every sideways motion on belt traction or assume every estimate error is delay.

The latest physical campaign, **I-91**, keeps the selected B060 native controller fixed
and runs straight, quarter-turn arc and figure-eight on the original map patch,
each from shaft −1/+0.3/+0.9 rad. All nine physical schedules complete; all final
goal samples are within 13.245 mm. But only 7/9 hold final position/speed/balance,
2/9 also settle full platform rotation, and **1/9 passes the complete screen**:
arc +0.9. **LIMITATIONS_REMAIN** under the user's explicit rotation-stop requirement.
Eight −1 retains 6.148°/s terminal angular motion despite good tracking; other
eight starts have ~23 cm path departures. Keep baseline unchanged; no phase
exclusion, threshold relaxation or new tuning. Section 35 preserves all results,
source-stage qualifications and the difference between near-goal and stopped.

The preceding assessment, **I-90**, checks the current-estimate local plant before
a conditional slope/configuration-aware LQR redesign. All 46 supplied-state
5 ms predictions complete, but four dynamic-accuracy gates fail: **14/18 checks
pass; STOP_LOCAL_MODEL_INADEQUATE**. Linear increment RMS error is 2.056 versus
allowed 0.720 mm/s; world-angular 0.006545 versus 0.003431 rad/s. The predictor
beats constant velocity but is not accurate enough under the declared screen.
Small pose errors do not validate dynamics because each step restarts from
measured state. Feedback bookkeeping reconstructs exactly; this does not prove
the gains cause the deviation. No new gains or Gazebo trajectory follow the
failed gate. Baseline remains selected. Section 34 records partial utility,
setup corrections and the limits of this negative result.

The preceding diagnostic, **I-89**, briefly holds only the existing nonzero
holding-feedforward output while keeping native angles, LQR, observer and all
other algorithms live. One fresh N/H pair replays the full original prefix to
106.5 s at 0.60 m/s belt caps. The initial terrain kick is identical; first
changed input 105.540 s. At105.635 s before release, velocity error worsens
41.650→45.681 mm/s; path changes−0.00954 mm, native-up improves 0.01282°.
Later local peak107.139→106.553 mm/s barely changes. Independent command,
native-formula and force/COM checks pass. Keep baseline: no permanent torque
freeze or accepted recovery fix, and no full 133 s settling claim. Section 33
preserves method, negative result, exact boundaries and remaining uncertainty.

The preceding trial, **I-88**, adds a sampled world-reference slew limit to the
rate-only idea while preserving native angles. It reduces the rejected I-87
trial's local velocity peak278→150 mm/s, but baseline is107 mm/s. Immediate
continuous1 s recovery is105.995 versus106.005 s, essentially unchanged. The
later full post-anchor durable benchmark improves117.675→115.685 s, including
later terrain/history effects; do not call that1.99 s faster isolated-kick
recovery. Terminal spin rises6.095→6.569 degrees/s. **STOP_CANDIDATE,77/79
checks pass**: local velocity and terminal-spin gates fail. Both fresh runs
complete133 s, and original baseline remains selected. Section32 records the
new method, limits, partial benefits and independent-verifier correction.

The preceding rate-only trial, **I-87**, isolates the desired-up angular-rate convention
without changing native desired angles. Two fresh full133 s B060 runs compare
native N against one local causal rate-only candidate R. Primary durable path
recovery improves117.675→116.415 s, but local velocity peak107.139→278.145 mm/s
and acceleration worsen; four nonregression gates fail. **STOP_CANDIDATE,
70/74 checks pass.** Both complete, and baseline remains selected. Final spin
also rises6.095→6.591 degrees/s; neither achieves strict rotational settling.
The target rate is derived from current inferred support, so adding it is an
extra feedback path, not automatically helpful independent feedforward.
Section31 retains the benefit, regressions and difference from I-43.

The latest diagnostic, **I-86**, reproduces all 79 I-82 B060 fields through
106.5 s and captures 1,300 physical 1 ms samples around the recovery interruption.
All positive pressure belongs to one small shell-A patch; no multi-contact
estimator expansion is justified by this event. Isolated contact-free solves
at 105.525 and 105.724 s are followed by reloading. The larger, later wheel-centre
velocity excursion develops while the native lean target changes. At 105.745 s,
wheel-centre/whole-COM X velocities are -122.048/-55.847 mm/s; internal motion
and reorientation contribute a substantial relative term. Commands are
unsaturated and momentum-observer wrench agreement is close. The target up
direction changes at 24.692 degrees/s while desired angular rate remains zero.
A rate-only matched ablation is proposed, not run or proven to improve recovery.
Section 30 preserves the distinction from I-43's mixed shaped-angle/rate trial.

The preceding terrain trial, **I-85**, completes one fresh native-versus-terrain-lean pair
and returns **STOP_CANDIDATE**, with 36/37 checks passing. Both use 0.60 m/s
belt caps. Primary two-second recovery starts at 117.675 s for N versus
118.325 s for T, 0.650 s later rather than the required one-second improvement.
Both then stay acceptable through 133 s. Timed RMS and peak improve modestly,
23.362→21.809 and 72.167→65.163 mm; that does not pass the recovery objective.
Per the user's stopping instruction, park terrain assistance with no tuning
or retry. Keep native LQR/observer/feedforward and investigate baseline velocity
recovery through current-contact/normal-reference transitions. Section 29
retains partial benefits, analysis corrections and causal limits.

The preceding audit, **I-84**, completes with a valid **STOP** for a map-informed
unloaded-drive preparation candidate. Mapped future support is complete at all
261 focus and 901 dense anchors, but both native and mapped preparation weights
are zero throughout 99.5–104 s, so the candidate changes no applied command in
that episode. No live zero-action trial or new physics is run. This identifies
an inactive control interface, not a visibility failure or a verdict against
cameras. Section 28 records the evidence and limits. The subsequent I-85 trial
implements one loaded-lean anticipation candidate; it is separate from this
preparation-only audit and does not establish an accepted map-control method.

The preceding assessment, **I-83**, measures recovery in the existing I-82
recordings without new physics. From the common 100.5 s anchor, 0.60 m/s first
enters the path-motion band after 3.380 s versus 9.460 s for 0.30, and its
one-second sustained entry is 3.380 versus 16.455 s. But the primary two-second
entry is **17.175 versus 16.455 s**: 0.60 is 0.720 s later on this criterion.
Its eventual good tail persists through 133 s; 0.30 has two late qualifying
exits. Neither meets the stricter simultaneous spin-inclusive conditions.
All criteria start outside at the anchor, so onset is left-censored, not a
measured disturbance-response latency. Section 27 explains the thresholds,
dwell sensitivity and persistence. The subsequent I-84 shadow audit does not
claim a map-driven recovery improvement.

The preceding experiment, **I-82**, completes two full 133 s Gazebo/DART native
figure-eight runs at −1 rad, comparing both belt operating caps at 0.30 versus
0.60 m/s after constructing the original gains. Moving timed XY RMS improves
**46.359→23.362 mm**, peak error **336.408→72.167 mm**, and final goal error
**32.880→0.877 mm**. All 111 setup and 30 fixed performance checks pass:
**PASS_CAPACITY_SCREEN** for this pair. An independent raw-array audit agrees
on 124 scalars and all 30 gate decisions, not additional independent tests or
a full repository suite. The fresh baseline exactly reproduces all 79 original
precision arrays over 26,601 rows. The first applied-command difference occurs
at 80.880 s; later force differences include changed prior histories.

The 0.60 variant nearly stops translating at the goal, but final-two-second
world-vertical rotation reaches 6.095°/s, above the 0.05 rad/s (2.865°/s) limit.
It passes position/speed/attitude settling and fails strict four-condition
settling; the 0.30 baseline fails position and rotation. The registered screen
preserves any native settling success, so this does not contradict its PASS.
This is a strong result for one case, with no automatic default promotion or
general motor-selection claim. Section 26 explains the comparison and retains
the earlier mixed I-49 capacity evidence on its different trajectory/start.

The preceding investigation, **I-81**, runs one unchanged native eight −1 prefix to
102 s and exactly reproduces all 79 original precision fields. Its 1 ms contacts
show belt A adds 10.598 N downhill alongside 3.234 N gravity at 100.900 s. Actual
and inferred belt A agree; preparation adds zero; the preceding belt request
−.889 m/s clips to −.300, with LQR roll/pitch correction the largest block. Whole-COM momentum
confirms the physical force. This identifies loaded-belt feedback as a next
causal-test target, without proving a cure or changing any controller. Section25
separates these pulses from braking intervals and from timing/preview hypotheses.

The preceding controller experiment, **I-78**, slows path progress around the unchanged LQR
and observer using current inferred geometry and nominal full-command pressure.
Desired position, velocity and acceleration remain coherent. Six fresh straight
runs complete; native arrays exactly replay the earlier baseline. Peak path
departures N→G are148.9→102.0,124.6→124.4,59.7→59.2 mm at−1.0/+0.3/+0.9 rad,
with0.985/0.600/0.005 s extra travel time. It fails two of82 fixed checks because
+0.3 peak speed and tilt increase. Keep G experimental. This is a reactive
policy, not a future contact predictor or a guarantee of command feasibility.
Section22 explains the test, retained failures and causal limits.

The preceding investigation, **I-77**, returns to the baseline. In a matched-prefix
straight −1 rad test, limiting only feedback joint-rate references during one
250 ms window reduces subsequent geometric peak error over 20.4–24 s from 148.9
to 22.0 mm. Removing only the worst 5 ms pulse does not help. This is a causal
diagnostic, not an adopted controller. The map has nearly parallel drive
directions even at the recorded pressure point. A separate figure-eight event
has actual rapid contact-normal changes, accurately reconstructed contact
wrench, and a rapidly moving normal-derived lean target with zero angular-rate
reference. Section21 gives the evidence and qualifications.

The preceding experiment, **I-76**, extends the same heading helper to straight,
90° arc and figure-eight routes, each at three starts: 18 corrected runs. All
complete. Heading RMS improves 8/9 pairs, but timed XY only3/9 and geometric
path distance4/9. The figure-eight is promising: every phase's geometric RMS
improves,39.87→15.54,27.91→22.22,32.73→17.21 mm; timed error improves 2/3.
Straight improves 1/3; arc 0/3. The screen fails42/207 control checks despite
686 consistency checks passing. Equal stopping totals 3 N /3 T conceal two lost
native successes and two different gains. A straight−1 T transient reaches
19.89° tilt/1.09 m/s/14.12 m/s². Keep T experimental; Section20 distinguishes
route-specific benefit from general improvement and retains setup/recovery history.

The preceding experiment, **I-75**, compares native N with trajectory-facing
heading T in six fresh S-path episodes. Both start aligned to the initial path
tangent, yaw argument 149.242843°, rather than the old 45°. All complete; all
212 setup checks pass, but 15/60 fixed control checks fail. Heading RMS N→T is
78.26→9.43°, 96.52→22.87°, 94.45→23.61°. Moving timed XY RMS nevertheless
worsens in all three phases: 19.66→33.82, 18.07→24.14, 20.08→27.01 mm. T ends
81.93/56.99/26.11 mm from goal and none passes original four-condition settling.
Pointing improves, with worse tracking. A +0.9 demand spike again comes through
rolling joint-speed references entering LQR, not a large direct heading torque.
Keep T experimental. This overlay retains zero LQR angular-rate references and
translation-only rolling allocation; full reference coordination is untested.
Section 19 gives the mechanism, exact rate distinction and limitations.

The preceding experiment, **I-74**, compares native N with native plus bounded
starting-heading hold H in six fresh S-path episodes. All complete and native
data reproduce I-73 exactly. H improves final stopping in two phases, but fails
12 of 66 fixed checks. At −1.0 rad moving XY RMS falls 47.31→24.38 mm and H
settles, ending 2.67° from its target; +0.3 settles near the goal but56.40° off
heading, and +0.9 ends53.46 mm and 91.42° off. A rare −1.0 unclipped request
spike is traced to enormous rolling joint-speed references entering LQR,
while the heading torque itself is small. Keep H experimental. Section18
separates the stopping benefit, heading authority limits and command regression.

The preceding experiment, **I-73**, runs nine fresh 45-second Gazebo/DART S-shaped
episodes: native N, guarded velocity A and geometry-plus-velocity C, at three
starting phases, with a ten-second final hold. Only rolling-reference routing
changes. All runs complete, but C fails 12 of 36 fixed control checks: tracking
improves at −1.0 rad, worsens at +0.3 rad and changes little at +0.9 rad. None
fully settles under the simultaneous position/speed/rotation/attitude criteria;
several return close to the goal but keep moving or rotating. Original heading
is free. Keep the original selected pipeline; neither A nor C is adopted.
Read Section 17 for the fresh motion evidence and its limited intervention scope.

The preceding experiment, I-72, chooses a physical point near the native observer's
equivalent point before applying the existing velocity/fused ranking. Its primary
accepted/fallback policy **C** makes **127** mistakes versus old policy A's
**124** and native N's **412**. On the same full primary rows, C improves point
RMS, p95 and maximum against N, but worsens RMS/p95 against A despite a smaller
maximum. It fails four of ten gates, including a small identity regression and
lower acceptance coverage, and is **not adopted**. Read Section 16 for the
spatial tradeoff. I-71's **STOP THIS HMM VERSION** decision remains in force;
I-72 does not restart HMM tuning. Its offline acceptance failure is not erased
by the later mixed driving comparison.
The I-68/I-69 force-boundary findings remain relevant qualifications on the
recorded pressure labels, but the user has **stopped the solver-investigation
direction**. Preserve that history without treating it as the next work item.

## Instructions for the ChatGPT reading this file

Use this document as project context. Explain mechanisms and equations in plain
language before introducing jargon. Help the student understand and defend the
work, including unsuccessful iterations. Distinguish **implemented live
behavior**, **offline observations**, **causal hypotheses**, and **proposals**.
Do not assume the repository, videos, or raw logs accompany this upload. Links
below identify evidence in the repository; ask for the relevant file when its
contents matter and are not supplied here. Never invent a result or describe a
simulator-truth diagnostic as information available to the live estimator.

The current choice is **gain-scheduled LQR, momentum observer, geometry-based
support estimation, rolling/holding feedforward, and short incoming-drive
preparation**. All work is simulation-only. Exact simulated body state is
allowed; contact truth is reserved for evaluation in the selected experiments.
No MPC, iLQR, particle filter, camera, LiDAR, SLAM, or live dynamic-contact
forecast currently commands the selected robot. There is a limited **kinematic
preview**, explained below. The code also contains alternative modes and
rejected candidates, so finding a module does not establish that it is active.
The temporal estimator remains an opt-in offline experiment. The geometry-first
selector is also opt-in: I-73 tests it only in rolling-reference generation,
while native support loads, gain routing, normal and support torque remain in
use. Neither is a particle filter or an adopted replacement for the support locator.

## 1. Mechanism, state, and simulator

The recorded Gazebo campaigns use **Gazebo Harmonic(gz-sim8.10.0),
DART6.19.5 via gz-physics7.5.0, ODE collision detection**. Earlier MuJoCo
studies are separate, and a MuJoCo state mirror supplies controller/model queries
without making the Gazebo plant a MuJoCo simulation. Older documentation using
the name Classic for these Harmonic recordings is incorrect.

The robot is a balancing platform supported by a ball-like wheel. A fork
connects the upper platform to a common shaft/carrier. The carrier rotates
relative to the fork; two hemispherical shells rotate independently relative
to the carrier. Each pole has a belt module fixed to the carrier. As the
assembly rotates, support can transfer between shell A, belt A, shell B, belt
B, and equatorial rim contacts. The two shells are not ordinary parallel
fixed-axis wheels. Their current geometry changes the direction and lever arm
through which each drive affects motion.

The nominal outer radius is **0.12 m**. The shells have a 0.11 m inner radius,
an equatorial half-gap of 0.010 m, and polar openings derived from the supplied
geometry. Collision/contact patches approximate these clipped spherical
surfaces. Mass properties are explicitly **illustrative design-study values**,
not measured hardware or a complete native-CAD inertia identification. Gear,
bearing, electrical, and belt-motor load dynamics are not modeled.

The generalized position has ten numbers:

```text
q = [world position (3), orientation quaternion (4),
     shaft angle, shell-A angle, shell-B angle].
```

The generalized velocity has nine:

```text
v = [world linear velocity (3), body-frame angular velocity (3),
     shaft rate, shell-A rate, shell-B rate].
```

A unit quaternion uses four coordinates for three rotational degrees of
freedom. Therefore `qdot = N(q) v`; quaternion derivatives are not angular
velocities. The small configuration error is nine-dimensional, and adding
nine velocity errors gives the controller's **18-dimensional tangent error**.
Orientation error is a three-component relative rotation, not subtraction of
four quaternion components.

| Input | Meaning | Unit | Reference-baseline absolute bound |
| --- | --- | --- | ---: |
| `u[0]` | Common-shaft torque | N m | 1.5 |
| `u[1]` | Shell-A torque | N m | 0.6 |
| `u[2]` | Shell-B torque | N m | 0.6 |
| `u[3]` | Belt-A surface speed | m/s | 0.30 |
| `u[4]` | Belt-B surface speed | m/s | 0.30 |

I-82 tests 0.60 m/s operating bounds for both belts in the physical plant and
measured-state mirror, after the original 0.30-based configuration and gains
are constructed. Native incoming-belt preparation also uses the operating
bound. The 0.60 variant leads the current single-case capacity comparison;
the table remains the 0.30 reference baseline, not a claim of automatic default
promotion. Torque limits and the selected control architecture are unchanged.

The belt channels prescribe ideal surface velocity at contact. They are not
torque commands to modeled belt motors. A shell joint-rate reference, meanwhile,
is a feedback target; it does not directly prescribe actual shell speed.
These distinctions matter when interpreting “effort,” acceleration, and motor
feasibility.

Recent driving evidence uses **Gazebo Harmonic with DART**, on a Marsyard2021
terrain derived from Leo Rover assets. A companion **MuJoCo** model supplies
mass/bias calculations, Jacobians, local LQR design, and private kinematics.
The measured-state mirror used by the selected controller has no live ground
contacts to query. This is not a claim that two engines have identical contact
dynamics. Physics advances in **1 ms** steps; commands are held for **5 ms**,
giving 200 Hz control.

Sources: [model configuration](../config/model.yaml),
[state/actuation interface](../src/spherical_wheel/sim.py),
[Gazebo interface](../src/spherical_wheel/gazebo/plant.py),
[Gazebo documentation](../GAZEBO.md).

## 2. Dynamics and the complete control loop

The model convention can be written

```text
M(q) vdot + c(q,v) = S tau + f_passive(q,v) + f_external.
```

`M` is the nine-by-nine mass matrix; `c` contains modeled velocity-dependent
and gravity bias forces. `S tau` applies the three internal motor torques.
Passive terms include modeled damping. Contact forces, including traction
created by prescribed belt motion, enter through `f_external`. A point force
has generalized load `J_point(q,p)^T F`; a contact couple adds its angular
Jacobian contribution. One cannot replace this geometry by a fixed wheel
radius for every configuration.

At each control time `t_k`, the selected loop does the following:

1. Read exact simulated `q_k, v_k`. Retain the input actually applied during
   the preceding interval, including clipping.
2. Compare momentum change over that preceding interval with modeled known
   forces. Filter the inferred external generalized load.
3. Infer a support normal, equivalent contact location, supporting patch
   identity, and approximate load shares from the wrench and current geometry.
4. Update normal/rim filtering and construct the current local support plane.
5. Read the timed XY position, velocity, and acceleration reference. Construct
   lean, rolling joint-rate/belt-speed references, holding feedforward, and
   support-dependent LQR feedback.
6. Blend incoming-drive preparation, apply enabled correction/fade logic, and
   clip the **total** five-input command to its bounds.
7. Hold that applied command for five 1 ms physics steps. Save diagnostics and
   advance nominal joint-reference bookkeeping.

The observer thus estimates a recent interval; it does not see the future.
The simulation pauses for controller calculations, so these recordings do not
establish a real computer's execution latency. Filtering, interval averaging,
current-geometry reconstruction, and actual computational latency are different
possible sources of timing error.

The selected source mode is named **`hardware`**, but this describes an
information boundary, not a hardware experiment. Generic `terrain_aware` mode
reads solver contacts; generic `momentum_observer` mode replaces the wrench
but still uses some solver support geometry. Neither should silently be called
the selected contact-truth-free configuration.

Source: [offroad control](../src/spherical_wheel/offroad_control.py).

## 3. What the LQR and feedforward actually do

LQR means **linear quadratic regulator**. Around a flat-ground equilibrium at
a particular support configuration, finite differences of the full 5 ms
held-command transition produce local matrices `A` and `B`. The design scales
state and input coordinates, reduces to the reachable subspace, and solves a
discrete algebraic Riccati equation. Growing discarded modes are rejected.
The default design uses the full 18-component tangent state; a separate
frozen-phase design function also exists and must not be confused with it.

The local objective has the familiar form

```text
sum_k [e_scaled(k)^T Q e_scaled(k) + du_scaled(k)^T R du_scaled(k)].
```

Balance, travel errors, and input use receive different normalized weights.
`R = diag(0.3, 0.3, 0.3, 1, 1)` in normalized coordinates. This is not a
calibrated electrical-energy cost: three inputs are torques and two are speeds.
The Riccati solution gives a linear feedback gain, rather than solving a new
constrained optimization at each sample.

For reference, the full flat-design state scales and diagonal weights are:

```text
state scales = [.15,.15,.005, .15,.15,.5, 1,1,1,
                1,1,.1, 1,1,1, 10,10,10]
Q diagonal  = [2,2,1, 30,30,.01, .001,.001,.001,
               2,2,.1, 4,4,.05, .01,.01,.01]
input scales = [1.5,.6,.6,.3,.3] in the mixed units listed above
```

The coordinate order is position, orientation tangent, joint position, linear
velocity, angular velocity, joint velocity (three entries per group). In the
scaled reachable coordinates, the discrete Riccati equation and gain are

```text
P = Ac^T P Ac - Ac^T P Bc (R + Bc^T P Bc)^-1 Bc^T P Ac + Qc
Kc = (R + Bc^T P Bc)^-1 Bc^T P Ac.
```

`Ac,Bc,Qc` are the reachable-subspace matrices, not the original full matrices.
The implementation maps this gain back through that subspace and physical
state/input scales. The numbers are design choices, not measured energy costs.
Runtime error modifications and gain interpolation still matter afterward.

A library stores local gains across shell/belt support phases. Runtime
interpolation blends nearby phase gains, then weights support families by
their **estimated** normal loads. The selected schedule measures phase against
world vertical, not the estimated terrain normal. A short inferred contact
dropout retains the previous loaded gain/reference. The shaft-command row
uses the ordinary startup design. However, I-59's identical-state audit found
swapping startup shaft rows changed requests by at most `2.53e-8 N m`; this
does **not** support that retained row as the explanation for phase sensitivity.

Runtime errors receive several deliberate transformations. XY position and
linear-velocity errors rotate into the current heading frame. Desired
orientation follows current yaw, making heading free in these trials, although
yaw-rate feedback remains. Height follows the measured terrain motion rather
than imposing a flat-height error. Shell material-angle errors are zeroed
because rotating an axisymmetric shell is not itself a balance error. The
selected rolling-consistent shaft error is `heading_x_error/R - pitch_error`.
All velocity feedback remains. These modifications are part of the actual
controller, beyond the textbook formula.

The pre-preparation request is

```text
u_request = u_equilibrium + u_rolling + u_holding - K_scheduled e.
```

**Rolling feedforward** uses inferred contact-point Jacobians to solve
horizontal no-slip velocity equations. Its five unknowns are three joint-rate
references and two belt surface speeds. Native least squares uses numerical
normalization `[5,5,5,0.3,0.3]`; those preferences are **not hard motor-speed
limits**, and native rows are not load-weighted. The three joint rates feed
the feedback reference; the two belt speeds feed directly into command
feedforward. The first three rolling torque-feedforward channels are zero.

**Holding feedforward** compensates modeled gravitational moments associated
with support offset and divides shell holding action using inferred loads.
The reference lean also accounts for desired acceleration and estimated
support displacement. Its 28-degree desired-lean ceiling is not a guarantee
that actual tilt stays below 28 degrees.

Finally, preparation and fade logic act before hard clipping. LQR's effort
penalty makes large commands expensive but **does not enforce an inequality**
such as `|u| <= bound`, anticipate clipped dynamics, or reserve balance
authority. The final actuator command is bounded; the internal request can
be much larger. Neither clipping nor a bound on a joint-rate reference
guarantees a bound on actual joint acceleration.

Sources: [LQR design](../src/spherical_wheel/control.py),
[gain library](../src/spherical_wheel/recovery_control.py),
[rolling allocation](../src/spherical_wheel/experiments.py),
[runtime integration](../src/spherical_wheel/offroad_control.py).

## 4. Momentum observer: information, frames, and timing

Define generalized momentum `p = M(q)v`. Then

```text
pdot = S tau + f_passive - c + Mdot v + f_external.
```

The observer subtracts the integral of the modeled known terms from measured
momentum change. It avoids directly differentiating measured velocity to
obtain acceleration. In the implementation, endpoint passive/bias terms use
trapezoidal approximations, and the `Mdot v` integral is approximated by
`(M_k-M_previous) * average(v_previous,v_k)`. Dividing the remaining momentum
change by the actual interval gives `interval_mean`, a nine-component
external-load estimate for the preceding interval.

The raw estimate is filtered as

```text
gamma_k = gamma_previous
          + (1 - exp(-100 * dt)) * (interval_mean_k - gamma_previous).
```

The cutoff is **100 rad/s**, not 100 Hz; its time constant is 10 ms. At 5 ms,
the new interval contributes about 0.3935 of the update. This filter and the
5 ms averaging introduce memory even with instantaneous computation.

Force rows 0–2 are world-frame forces. Moment rows 3–5 are converted from the
free-joint/body convention to world coordinates using midpoint orientation
before filtering; they describe moment about the wheel/free-joint centre.
Rows 6–8 are scalar generalized loads at the shaft and shell joints. Mixing
world moments with untransformed body-frame moments would be an error.
The selected live support locator consumes the six resultant force/moment
components. The extra three joint-load components are used in the recent
offline diagnostics; their proposed veto/scoring rules are not active control.

Inputs are pose, velocity, the previous **actually applied** command, model
mass/bias/passive terms, and time. No acceleration sensor, current reading,
solver contact force, or true contact point is required by this calculation.
The simulated direct-torque model converts known motor commands to modeled
torque. That is not experimental evidence that commanded torque always equals
real motor torque. A future robot would need suitable sensing/calibration;
there is no actual robot in this project yet.

Internal motor torques cancel in free-body resultant rows, but affect joint
rows and known momentum balance. Belt traction is external contact load, not
a fourth/fifth generalized motor-torque input. Any unmodeled friction, unknown
push, inertia error, or measurement error can also appear in the residual.
“Observer output” therefore means inferred total external load, not uniquely
ground contact or an exact contact decomposition.

Source: [MomentumObserver](../src/spherical_wheel/contact_sensing.py).

## 5. From wrench to support, and why a close point can be wrong

The first six observer components provide net force `F` and centre moment
`M`. For a single ideal point force, `M = r cross F`. Known spherical geometry
and compression constraints help choose a support normal and point near
`centre - R * normal`. Current shell/belt band geometry then assigns a family.
Special equatorial-rim handling can infer a two-rim distribution. Normal/load
filters temper changes, especially near the gap.

This is an **equivalent-support construction**. A moment parallel to `F`
cannot be explained by a pure point force; multiple contacts can contribute
the same net wrench. Estimated family loads are derived from that same wrench
and geometry, not extra independent load sensors. A single resultant cannot
generally recover arbitrary contact points, tangential forces, free couples,
and load shares simultaneously.

Point accuracy and identity accuracy are different. Near a shell–belt seam,
two nearby points can belong to different driven bodies. A previously audited
example had only 0.315 mm position discrepancy yet assigned belt A while shell
A carried the load. That changes speed references and gain selection even
though a point-distance plot looks excellent. It does not by itself establish
whether filtering, geometry, force distribution, or another modeling choice
caused the mistake.

The estimator also reports a friction/slip-related diagnostic. With inferred
contacts it is based on reconstructed material-point motion. It is not an
independent true-slip sensor. Estimated friction is reported rather than
hard-limiting commands: earlier friction-based torque reduction harmed
balance. Exact support identity, arbitrary multi-contact reconstruction, and
continuous transfer of control authority remain limitations.

Source: [SupportLocator and ContactEstimator](../src/spherical_wheel/contact_sensing.py).

## 6. Is there contact prediction? Yes, but only a narrow preview

The active synchronizer integrates current generalized velocity forward on a
private kinematic model for **120 ms**, against the current observer-derived
local plane. It checks whether a shell/belt patch may become geometrically
exposed, then prepares an incoming drive to reduce predicted ground-tangent
material velocity. This is more useful than simply equating shell angular
speed with belt linear speed: the matching condition depends on lever arm,
body motion, and orientation.

An unloaded shell uses a torque speed correction, with a numerical target
ceiling of 20 rad/s and blend capped at 0.35 because its reaction torque moves
the platform. Belt preparation requests bounded surface speed. At an estimated
5% normal-load share, preparation weight is zero and loaded feedback takes
over. This switch is not guaranteed command-continuous.

It predicts **geometric exposure under constant velocity**, not future force,
load sharing, slip, exact touchdown time, unknown bumps, or a dynamically
closed-loop trajectory. It has no future terrain map. Prior dynamic forecasts
and four-direction camera-memory work were exploratory and are parked.
“No prediction at all” and “we predict future contact dynamics” would both
misdescribe the selected system.

Source: [ContactSynchronizer](../src/spherical_wheel/synchronization.py).

## 7. Velocity consistency and the offline experiment series

The student's idea was to infer contact from disagreement between intended
travel and actual travel. The more controlled version compares **measured
joint/belt motion plus candidate geometry** with independently available body
velocity. A wrong effective radius/family can create disagreement, but so can
slip, saturation, transient dynamics, poor excitation, or model error. Desired
speed alone does not identify the cause. In this ideal belt model, previous
applied belt speed is known; it is not a simulated encoder/current measurement.

I-60 formed a frozen bank of **102 candidates**: 17 observer-normal seeds
within a 10-degree cone, across four spherical patch bands and two shell rims,
mapping to four family labels. Geometry, moment consistency, and measured
velocity supplied scores. Fixed excitation, residual, separation, and margin
rules allowed abstention. These scores are not calibrated probabilities, and
the observer-conditioned domain can omit a good alternative. This is not a
particle filter and it has not replaced the live locator.

### Common evidence and notation

I-60–I-67 and I-70–I-72 reuse three I-58 **native** 44-second Gazebo/DART Mars figure-eight
recordings: shaft starts **-1.0, +0.3, +0.9 rad**, initial yaw 45 degrees,
unchanged input bounds. Each has 8,801 saved states. The primary `[1,41)`-second
evaluation mask has **23,423** states with at least 1 N total normal load and
one uniquely dominant family carrying at least 90%. Weaker contacts remain
possible; “dominant” does not mean strict single contact. Contact truth is
used for these offline labels and checks, not the selected live loop.

`N` denotes the original native equivalent-support result. `F` denotes the
frozen velocity/fused proposal. Offline policy `A` uses F's point/family when
accepted and otherwise N. A has **124** family errors, improves 294 native
errors, and introduces six harmful changes relative to N. There are 6,902
accepted proposals: 18 wrong, including 12 where N was also wrong. Acceptance
covers 86.60% of ambiguous motion-eligible rows but only 29.47% of all primary
rows; it is not near-universal replacement coverage. The 294
useful and six harmful opportunities are small, correlated row sets, not
300 independent trials.

`Nalt` is a **physical candidate from the frozen bank in N's family**. It is
not N's original equivalent point. Family correctness is also not proof that
the candidate point or force representation is correct.

`C` is introduced in I-72: accept that experiment's new geometry-first fused
family/physical point, otherwise keep N's family/equivalent point. It differs
from A, which retains the old I-60 proposal and acceptance. Neither policy is
the selected live controller's adopted replacement.

| Iteration | Question and result | Decision |
| --- | --- | --- |
| [I-60: velocity ranking](iterations/2026-11-27/velocity-contact-ranking/README.md) | Raw wrong/unknown labels 412→109; all 12 shadow gates pass. Accepted F has 18/6,902 errors versus N's 306 on the same rows. Velocity-only and fused labels are identical. Raw point RMS 3.134→2.672 mm, but maximum 26.91→44.04 mm; A's maximum is 29.843 mm. | Useful offline identity evidence, unsafe to assume improved feedforward geometry. No adoption. |
| [I-61: joint-load veto](iterations/2026-11-27/contact-load-consistency/README.md) | Compare three extra joint-load components with `J^T F`; fixed bound `0.03 + 0.10 R norm(F)` N m. Removes one harmful override but loses 30 useful corrections: A's 124 errors become 153. Five of 13 gates fail. | Reject this veto. |
| [I-62: threshold tuning](iterations/2026-11-27/contact-load-tuning/README.md) | 3,721 shared nonnegative `(a,b)` settings in `a+bR norm(F)`, with whole-start holdouts. No qualified training/full setting. Best label-only count is 123, but retains bad point tails. Point-safe grid minimum is 221 errors. | Parameter adjustment insufficient for the combined goals. |
| [I-63: condition-dependent allowance](iterations/2026-11-27/contact-condition-diagnostic/README.md) | Add `c max(u,s)`, using observer innovation `u` and seam/rate risk `s`. An exact necessary-condition audit still forces 99 useful losses to remove the bad peak. | Stop before the conditional 18-schedule fit. Excludes this rule class, not all adaptive methods. |
| [I-64: matched load history](iterations/2026-11-27/contact-load-history/README.md) | Match raw interval forces and the observer's filter using frozen estimated A shadow-path history on recorded native motion. Correct-family RMS 0.05828→0.03721 N m on 6,884 paired accepted rows, improving every start: model-consistency Q1 passes. Discrimination Q2 fails; shadow policy has 128 errors and prevents none of six harmful changes. | Better time-consistent comparison, no adopted veto. |
| [I-65: covariance-aware relative score](iterations/2026-11-27/contact-covariance-ranking/README.md) | Fit shared three-vector bias/covariance on two whole episodes, score the third. Useful preferences improve 244→253/294 and harmful rejections 1→2/6 versus relative max-component scoring. Shadow result is 163 errors: loses 41 useful corrections to prevent two harmful changes. Point maximum stays 29.843 mm. | Different method, net regression; no adoption. |
| [I-66: point versus load representation](iterations/2026-11-27/contact-geometry-load-audit/README.md) | On those 41 lost useful corrections, sampled-point replacement lowers joint-vector RMS 0.13926→0.10568 N m, 24.1%. Thirty-seven improve, four worsen; the registered criterion fails because the -1-rad focus case worsens. Truth-assisted relative preferences become 276/294 useful, 4/6 harmful. | Geometry matters, but does not explain all disagreement. Diagnostic only. |
| [I-67: original-bank capacity](iterations/2026-11-27/contact-bank-audit/README.md) | Existing usable candidates reproduce all 29 newly correct I-66 reference-point decisions. On the 41 focus rows, selected median distance is 6.26 mm versus 0.81 mm for the nearest usable candidate. Known-correct-family any-point capacity is 27/41 focus, 280/294 useful and 5/6 harmful. | Selection opportunity within the existing bank; no deployable selector or live improvement. |
| [I-70: hybrid temporal modes](iterations/2026-11-27/temporal-contact-modes/README.md) | Implements a causal 21-mode rolling/slip, single/pair/unknown estimator. Primary mistakes A124→564; frame evidence305 and no-edge temporal control646. Matched point RMS improves but maximum worsens; six of sixteen gates fail. | Completed shadow experiment, not adopted. Section 14 separates identity errors, abstention, multi-contact and timing results. |
| [I-71: endpoint-pair stopping ablation](iterations/2026-11-27/endpoint-pair-ablation/README.md) | Keep nine singleton/unknown endpoint modes and preceding-interval pair edges, using frozen I-70 costs. Primary mistakes fall to425 but matching frame has303; every phase regresses. Four of eight continuation checks and seven of sixteen adoption gates fail. | Stop this HMM version without tuning. All471 true pair-label rows remain errors in the full loaded-set comparison; Section 15 gives the scope. |
| [I-72: geometry-first velocity selection](iterations/2026-11-27/geometry-first-contact/README.md) | Choose one physical candidate per family nearest native N's equivalent point, then reuse fixed I-60 ranking/acceptance. Primary C has127 errors versus A124; acceptance6848 versus 6902. Full-primary point RMS/p95/max improve against N, but RMS/p95 worsen against A despite a better maximum. Four of ten gates fail. | Mixed spatial benefit, configured selector rejected; no tuning or live adoption. Section 16 retains the complete comparisons. |
| [I-73: fresh S-path rolling-reference comparison](iterations/2026-11-27/contact-reference-control/README.md) | Nine new45s Gazebo/DART episodes, N/A/C ×three phases. Only rolling reference/feedforward records change. Allcomplete; C fails12/36controlchecks and noneof9fullysettles. −1.0tracking improves, +.3regresses, +.9littlechange. | No consistent motion gain; original pipeline retained. Section17 distinguishes positionreturn, motion and freeheading. |
| [I-74: bounded starting-heading hold](iterations/2026-11-27/heading-hold-control/README.md) | Six new matched N/H S episodes, exact native replay. H improves stopping in two phases; only −1.0 meets the additional heading tolerance. Twelve of 66 fixed checks fail, including command magnitude/rotation peaks and+.9tracking. | H remains experimental. Section18 explains configuration-dependent helper availability and the rolling-reference/LQR demand spike. |
| [I-75: trajectory-facing heading](iterations/2026-11-27/tangent-heading-control/README.md) | Six fresh aligned-start N/T episodes. Heading RMS improves in all three, but every moving XY RMS worsens; 15/60 fixed control checks fail. No T meets original four-condition settling. | T stays experimental. Section 19 distinguishes an improved heading objective from tracking, command feasibility and a fully coordinated yaw reference. |
| [I-76: heading across three routes](iterations/2026-11-27/tangent-heading-routes/README.md) | Eighteen corrected N/T runs all complete. Heading improves8/9, timedXY3/9, geometric path4/9; eight geometric RMS improvesall3, arcnone. Fixed screen fails42/207 checks. | T remains experimental. Section20 preserves a real eight path benefit, stopping/transient regressions, numerical endpoint correction, client recovery and exact replay. |

Every row is offline saved-log work, not a new driving improvement. Episodes
were inspected before these later analyses; whole-episode holdouts reduce
leakage but do not create prospective validation. No table row should be
presented as a completed hardware test or an adopted control upgrade.

### Why the later load comparisons differ

I-61's instantaneous filtered-load comparison mixes current geometry with
filtered force/history. I-64 compares raw interval load directly (M1), or
filters predicted load using its own frozen estimated A contact history (M2),
with one observed seed and 200 ms warmup. It does not re-seed from observed load
every sample or double-filter raw force. The M2 veto restores all 30 useful
corrections lost by M0, but loses four different useful corrections: net 26
fewer, not a uniform repair. The raw M1 absolute veto has 132 errors; that is
different from I-65's relative scoring experiment.

I-65 fits one shared residual mean/covariance for both branches, with equal
episode weights and at most one known-correct-family training branch per
timestamp. **Training uses simulator family labels** from the other episodes;
held-out inference does not. “Correct family” does not certify a correct point.
Fixed 0.2 trace shrinkage and a 0.05 normalized standard-deviation
floor regularize it. This models residual variation, not pure sensor noise.
The score changes both bias handling and covariance weighting; its result
does not isolate a benefit from correlations alone.
Ambiguous predicted patterns retain A. Most accepted pairs are same-family
duplicates, so only a small fraction provide meaningful identity competition.

The native-equivalent history control also deserves care: its assigned-body
point is materially invalid on 1,817/23,423 primary rows, although the virtual
Jacobian remains finite. This is a history-model diagnostic, not evidence of
a physical contact there. Physical F/Nalt comparisons retain separate validity.

I-62/I-63's **217-error bound** is a lower bound for the specified frozen
nonnegative affine rule: reject the required worst point and lose at least
99 useful changes, with at most six harmful changes available to repair,
giving `124+99-6`. It is not an achieved result, nor an impossibility theorem
for all contact estimation, nonlinear thresholds, or future data.

## 8. What I-66 can and cannot establish

The raw observer load averages the preceding **5 ms**, whereas saved truth
points/normal loads come from the **last reported 1 ms physics step**.
Those points are normal-load-weighted centroids, sometimes inside the sphere;
they are not guaranteed individual contact or wrench-equivalent points.
Individual force vectors, intervening per-contact histories, and true joint
generalized loads were not saved for these three native episodes. Older
substep recordings from different runs cannot fill the gap.
Saved total truth force/moment are float32 endpoint context, not an exact
5 ms reference; high-precision pose and centroid records do not restore the
missing per-substep force history.

I-66 keeps current recorded pose and raw observer force fixed. It compares:

- **C:** the correct-family physical candidate, F first or otherwise Nalt;
- **T:** replace only C's point with that family's sampled centroid;
- **W:** assign the full inferred force and centre moment to that family,
  allowing a free couple rather than requiring a point force;
- **S:** split observer force by sampled normal-load shares, assuming a common
  force direction, using each family's sampled centroid.

On the 41 focus rows, C→T improves pooled RMS but not every starting phase.
W lowers RMS further to 0.06893 N m and meets the unchanged component bound
on 41/41 rows; T and C meet it on 39/41. W uses additional information from
the **same observer**, so it is not independent ground truth. S equals T on
this focus cohort, not a validation of general multi-contact force routing.

At **35.205 s**, the correct physical Nalt belt point is **26.04 mm** from
the sampled centroid; replacing it fixes that relative decision. The native
equivalent point is a different point and must not be assigned this distance.
At **32.110 s**, correcting a 2.79 mm point displacement worsens agreement,
while W helps. Structurally inactive joint rows impose error that moving a
point cannot repair. Such a floor does not imply the old component bound must
fail or explain every remaining failure. These observations support both
geometry sensitivity and remaining load-model disagreement. They do not
uniquely prove observer lag,
slip, multi-contact, or a simulator fault. The truth-assisted counterfactual
also keeps a known-wrong branch unchanged; it is explanatory, not deployable.

## 9. Earlier controller trials and unresolved limits

MPC was explored in I-31–I-38 but did not deliver reliable settling sufficient
to replace LQR. MPC is only better when its model, objective, horizon,
constraints, and solver match the problem. iLQR and particle filtering were
discussed; neither is selected. Camera/terrain-memory and dynamic preview
experiments similarly did not establish improved driving.

Bounded rolling allocation, configuration-dependent effort, reference guards,
normal-relative gain scheduling, and total-command allocation were tested.
Some improved individual starts, but failed broader gates. For example,
I-56's bounded total-command candidate worsened peak tracking 116.26→136.16 mm
and final error 42.65→76.72 mm. I-58 smoothing improved the -1-rad lead case
but regressed other starts. Completion, numerical constraint satisfaction,
and adoption are separate outcomes.

The main unresolved issues are:

- **Configuration-dependent authority.** Useful drive directions can nearly
  coincide, or a lever can vanish. Matching a sideways request may require
  huge opposing rates. Both hemispheres need not be loaded; shaft rotation,
  shell rotation, and body attitude all matter. Tilt alone is not the cause.
- **Saturation and handoffs.** Large pre-existing errors combined with a
  support/gain change can produce a request jump, followed by clipping.
  Pre-spinning an unloaded shell also produces reaction torque and can affect
  yaw. No global stability certificate covers interpolation, switching,
  clipping, and nonlinear rough terrain.
- **Turning and phase sensitivity.** Timed reversals can overshoot or delay;
  initial phase changes later support and command history. A good -1-rad
  video does not establish robustness at +0.3/+0.9 rad.
- **Ambiguous inference.** A good equivalent point, correct family, plausible
  net wrench, and correct force history are different tests. Multi-contact
  remains incompletely observable from the present signals.

For an illustrative two-direction calculation, suppose effective drive
directions are `(1,0.01)` and `(1,-0.01)`. To obtain lateral velocity
`(0,0.10)` m/s, their equivalent speed coefficients must be `+5` and `-5`
m/s: large forward components cancel, leaving a small sideways component.
This is a toy explanation of poor authority, not a measured robot event.
An effort cost can accept lateral error instead; it cannot create a missing
physical direction.

Sources: [teammate handoff](TEAMMATE_HANDOFF.md),
[iteration ledger](../ITERATION_LOG.md),
[presentation notes](iterations/2026-11-27/README.md).

## 10. Questions to practice explaining

**Why can a slow requested path saturate a belt?** Because the total command
also balances the platform. At recorded 6.825 s, desired planar velocity is
about `(0.0324,0.0313)` m/s, but belt-A request is 0.83474 m/s and applied
speed 0.30000. LQR contributes +0.84380 and rolling feedforward -0.00906;
orientation/angular-rate terms account for 88.6% of the positive LQR request.
This particular saturation is not mainly rolling feedforward. It does not
establish the cause of every trajectory deviation.

**Isn't effort penalization already a hard constraint?** No. Finite quadratic
costs permit large requests for sufficiently large errors. Final clipping
protects command magnitude but changes the realized dynamics. A constrained
total-command allocation or reference governor could account for limits, but
must preserve balance and pass multi-phase tests. Prior versions regressed.
Higher motor speed is a design hypothesis, not a substitute for this analysis;
the ideal belt model omits real torque-speed and power limits.

**Must the robot reach every point at a specified time?** Not inherently.
Geometric path following can adjust progress to conditions. The selected
controller tracks a timed reference; switching to progress-based following
would be a new design with separate evaluation, not a setting already active.

**Why not determine contact from measured velocity alone?** Different
candidates can predict nearly identical motion; low motion gives little
information. Slip and actuator limits can mimic geometry error. Use genuine
measured rates and independent body motion, retain unknowns, and compare
competing hypotheses rather than equating mismatch with one cause.

**Why doesn't lower joint-load error prove the right contact?** Both candidate
models may be poor. At 35.205 s, I-65 covariance scores are about 132.65 for
wrong F and 137.81 for correct Nalt: a relative win still chooses wrong.
Both are far above the relevant training 95th percentile, about 9.56.
Torque-null directions can also make different points indistinguishable.
Full-wrench W relaxes the point-force assumption, so lower residual is not
independent confirmation of physical identity.

**Can we blame estimation lag?** Distinguish the recordings. The older three
episodes lack full substep force history; the identical-motion I-68 replay
adds it for the −1-rad phase. At 32.110 s that replay establishes contact
transfer inside the preceding 5 ms, rather than CPU delay. Filtering and
interval averaging still matter. I-70 tests an approximate mixed-interval
model, but its failed gates do not establish a general timing correction.

**What is the defensible project contribution?** Integration and evaluation
of this mechanism/model, momentum-based support construction, contact-aware
references/feedforward, scheduled feedback, drive preparation, and controlled
diagnostics. LQR, Riccati solvers, and generalized-momentum observers are
established methods. Rejected experiments are useful evidence about where
this integration fails, not new control-theory proofs.

## 11. I-67: does the original bank already contain a useful point?

**Completed offline, with original points and rules unchanged.** The audit
uses 705 saved rows: all 294 useful and six harmful opportunities, plus the
14 fixed I-66 event windows. It reconstructs the original 102 slots from saved
pose and normal estimates, retaining the original usable-candidate mask.
It does not add points, expand the 10-degree cone, relax compression gates,
refit covariance, or alter the controller.

The original selector minimizes a fused score combining normal-angle prior,
net-moment mismatch, and tangential velocity mismatch. I-67 asks a different,
evaluation-only question: **given the known correct family, does any existing
usable point produce a correct relative I-65 joint-load preference?** The
wrong-family branch and all comparison rules remain fixed. Truth identifies
the family and reference only for this audit.

All **29** newly correct I-66 sampled-point decisions can be reproduced by an
existing usable candidate: 27 rejected useful corrections and two additional
harmful rejections. No target repair requires enlarging the bank. On the 41
focus rows, median selected-point distance is **6.26 mm**, compared with
**0.81 mm** for the nearest usable point. The nearest pre-admission projection
is the same distance on every focus/harmful row: the tested admission rules
are not hiding a closer projection on those rows.

The known-family existence counts are 27/41 focus, 280/294 useful and 5/6 harmful.
These are **capacity**, not an achieved new estimator. Existing-point capacity
must retain the original success by set inclusion, so its nonregression is an
invariant, not evidence of generalization. Fourteen focus rows still fail the
frozen load comparison with every usable correct-family candidate, and the
sampled reference also fails on those same rows.

At 35.205 s, the original correct-family belt point is 26.04 mm from the sampled
centroid, while an already usable point is 4.70 mm away. The fused selector
nevertheless prefers its original point because the velocity-cost advantage
outweighs the other terms. This explains the computed choice; it does not
prove physical slip or an implementation bug. In the fixed 41 focus rows,
the normal prior supplies the largest extra penalty for the nearer point in
26 cases and velocity in 15; velocity dominates all six harmful cases. One
universal weight adjustment is not established.

Closest geometry and lowest load score are different objectives. On the six
harmful frames, minimum-load-score points have median centroid distance
19.50 mm even though nearest-geometry points have median distance 3.28 mm.
Ambiguous lever directions and model mismatch can favor a low-residual point
that is poorly localized. Choosing the nearest recorded point requires truth;
choosing the minimum load score alone is not a validated solution either.

At I-67, the proposed next target was point selection within the existing bank,
with velocity and load-model assumptions examined explicitly. I-68 below now
provides matched substep records for one starting phase. Candidate expansion
and new weights remain proposals; no live control upgrade is adopted.

## 12. I-68: the observer interval and hidden force routing

One new **unchanged native LQR replay** reproduced I-58's −1-rad, yaw45° Mars
figure-eight over the full 44 seconds. Control and observer still update every
5 ms; an evaluation-only recorder copies state and all contact rows after each
1 ms physics solve. There is no intermediate command or observer call. All
59 old precision fields and all 8,801 control rows reproduce byte-for-byte.
This is stronger logging of identical motion, not improved tracking.

At time t, the observer's raw load describes the preceding `[t−5ms,t]`, while
the old contact summary described only the final 1 ms solve. For each solve,
map the reported force with the point Jacobian at its pre-solve pose. Average
native generalized loads over all five solves, then apply the observer's one
interval-midpoint rotation to its base angular rows. Repeating at post-solve
poses is a sensitivity control, not an accuracy-confidence interval.

On 8,000 primary rows, `1 <= t < 41 s`, joint-vector RMS discrepancy is
**0.0000866 N m** with this integrated reference versus **0.1163 N m** using
only the final solve. Post-pose mapping gives 0.00164 N m and still improves
on the final-solve comparison. All fixed windows pass both controls. The
observer is therefore closely consistent with this simulation's reported
force history. The reference does not export contact couples or independently
measure every solver constraint load; this is not a hardware accuracy claim.

Two events explain why that distinction matters:

- **32.110 s:** three shell-B positive-pressure samples precede two belt-B
  samples. The endpoint looks belt-only, but the observer's shell-B load
  `+0.016193 N m` matches the integrated shell contribution `+0.016228 N m`.
  This is temporal contact transfer within the observation interval. It does
  not establish CPU delay or simultaneous two-contact support.
- **35.205 s:** belt B has all the positive normal pressure, yet two admitted
  shell-B records carry tangential force of 26.53 N and 12.72 N with zero normal
  projection. Their integrated shell-B torque is `−0.206606 N m`, matching the
  observer's `−0.206627 N m`. Their positive depth retains them in native wrench
  sums, but normal-load weights exclude them from family loads/centroids/counts.
  Thus “belt-only” was a pressure label, not a statement that no shell force
  existed. The original observer did not invent this shell torque.

A separately sealed **posthoc** screen finds near-zero-normal, nonzero-tangent
records in 290 of the 8,000 primary intervals, including the good control.
The numerical detection rule is `abs(Fn) <= 1e-10*max(1,|F|)` with
`|Ft| > 1e-8 N`; it is not a learned physical uncertainty threshold. All selected
rows are admitted, and rejected forces are zero. Presence alone does not prove
poor tracking. Their zero-normal tangential behavior needs an installed solver/
contact-reporting audit before treating it as valid Coulomb friction or a proven
implementation bug. At I-68 the source inspection did not establish its internal cause; I-69 below
now connects the installed solver approximation to these specific records.

The late event also has actual-point rolling mismatch: pressure-weighted slip
RMS is 0.133 m/s before the solves and 0.139 m/s after. The post-solve values at
32.110 s and the good 7.875 s control are only 0.000281 and 0.000329 m/s. Thus
not every pre-solve contact velocity is persistent slip, but the later event
really limits the strict zero-slip model. Its intrinsic-normal discrepancy is
7.24 degrees; that does not identify a universally better normal-prior weight.
These slip diagnostics use positive-load solver contacts and omit zero-pressure
rows from their pressure weighting.

The old I-60–I-67 counts remain historical comparisons against **dominant
positive-normal-load labels**. They were not rerun or relabeled here; one phase
cannot establish corrected rates across three phases. A family that is “wrong”
against that pressure label can still be a body carrying reported tangential
force. The conditional bank-capacity results also remain offline existence
counts, not deployed improvements.

At I-68 the next target was the contact-force/normal boundary and evaluation
labels. I-69 below completed that diagnostic connection. The user subsequently
parked solver investigation; this paragraph is historical, not an instruction
to reopen it. LQR, momentum observer, geometry support locator, feedforward and
incoming preparation remain selected. No new selector or controller is deployed.

Fourteen recorder and thirteen numerical contracts pass; independent real-model
Jacobian checks agree near floating-point precision. The compact 14.13 MB input
package restores all 36 trace arrays and both ten-field precision bindings
byte-exactly on two NumPy versions. Its cached replay reproduces 58 analysis
arrays and scientific report values exactly. Full models/rollouts remain local.
The [I-68 record, comparison and four annotated events](iterations/2026-11-27/contact-interval-replay/README.md)
include the protocol, failed setup/analysis stages and portable reproduction.

## 13. I-69: source of the zero-normal tangential forces

The follow-up separates three levels of evidence: official implementation,
a controlled test of the installed library, and the actual original episode.
The contact solver first solves normal constraints, sets tangent impulse bounds
from those intermediate normal impulses, then continues solving the coupled
system. Later normal impulses can change while the earlier tangent allowances
remain fixed. This is a documented approximation in DART's ODE-style Dantzig
solver; a successful return does not guarantee the final dependent bounds.

For ideal pointwise friction, each tangent component should satisfy
`abs(lambda_t_i) <= mu_i*abs(lambda_n)`. A two-direction friction pyramid and
a circular cone differ, but both require zero tangential impulse at zero normal.
Here the installed solver can retain a sideways impulse even when its final
pressing impulse becomes zero.

A new standalone executable uses the existing installed library with one
registered positive-definite3x3 problem. Dantzig returns success with
`(normal,tangent1,tangent2)=(0,.7,0)`, satisfying its frozen absolute boxes but
violating the zero tangent allowance implied by the final normal. These are
normalized test units. Default PGS fails to converge on the same problem, so
switching to PGS is not an established correction.

Then a private diagnostic hook copies the original native solve inputs,
outputs and applied contact impulses while delegating the installed functions
unchanged. Replay the full −1-rad, yaw45° Mars figure-eight. All59 control
precision arrays and all 36 prior1ms trace arrays reproduce byte-for-byte.
Logging changes no motion, command, observer, plugin or solver method.

Across the 20 physics steps preceding the four fixed times, all 20 Dantzig calls
return success; PGS is unused. There are 140 applied contacts. Every applied
impulse matches its solver solution segment exactly; impulse/normal/basis/dt
reconstruct the reported force within 3.55e−15N. All140 contacts match exports,
with25 nonzero-force contacts unambiguously assigned to material families.

The previously confusing shellB records are directly tied to those solutions:

| Actual physics time | Applied `(normal,t1,t2)` impulse, N s | Tangent limits from final normal |
|---|---|---|
| 35.203s | `(0,.0201248655,−.0172934405)` | `(0,0)` |
| 35.205s | `(0,.0104874728,−.0072003873)` | `(0,0)` |

Their forces26.53N and 12.72N already exist in the applied contact solve and
match the old bridge records. Thus the specific zero-normal tangential-force
anomaly is localized to the installed friction approximation, and the observer
is responding to loads that the simulation really applies. This is stronger
than an unexplained force/normal pairing discrepancy.

Twelve of 140 selected applied contacts violate final-dependent tangent-component
bounds. Two occur in the good7.875s control; none occurs in the 32.110s interval,
where temporal transfer remains the explanation. Five occur at each later
anchor35.055/35.205s. These selected counts are not trajectory-wide frequencies,
and the good-control occurrence prevents a claim that this mechanism alone
causes poor tracking. The specific large trajectory deviation remains incompletely
explained.

At I-69 a possible follow-up was to validate a contact-solver/model correction
on saved problems before more driving. The user stopped that direction; no
corrected solver is implemented or adopted. Changing only exported force values
would leave actual simulated dynamics and the observer inconsistent, so the
finding remains an interpretation limit. The current work instead retained
the baseline and tested the separate shadow estimator described next.

The [I-69 record and explanation PDF](iterations/2026-11-27/contact-force-boundary/README.md)
include source/package provenance, controlled/native evidence, independent
checks and cached numerical replay. Full new rollouts remain local; the compact
package retains the solver problems and 20 selected contact contexts without
claiming to restore the entire simulation.

## 14. I-70: an implemented hybrid estimator, not an adopted replacement

This experiment runs only on the three saved native episodes, processing all
26,403 frames. It changes no robot command and generates no new physics. The
question is whether remembering plausible contact modes improves decisions
over time, rather than selecting one explanation independently every sample.
All inference outputs were sealed before evaluation labels were opened.

The estimator tracks **21 modes**. Four single-family support sets and six
two-family sets each have a rolling and a slipping version; an additional mode
means unknown. For example, “shell A rolling” and “shell A plus belt B slipping”
are different hypotheses. A pair permits two separate contact forces, each
carrying at least 10% of their combined normal load. Each point supplies force
only; no independent contact couple is fitted. It cannot represent three
families or arbitrary multiple points within one family. These modeled sets
must not be confused with proof of simultaneous physical contact.

Inputs are measured-state primitives already allowed in simulation: pose and
velocity, previous applied commands, the raw nine-component observer estimate
for the preceding interval, the filtered-wrench-derived normal hint, and known
robot geometry. Candidate point velocities include prescribed belt surface
motion. No solver contacts, true points/load shares, terrain map, reference
trajectory or future samples enter inference. Exact simulated body state is
still permitted; there is no independent new contact sensor.

The original 102-point bank is retained. Each family keeps at most two points:
one favored by geometry and one by geometry plus rolling-motion consistency,
with duplicates removed. At a complete single/pair point combination, a
nonnegative least-squares calculation fits separate forces inside assumed
friction pyramids to explain all nine observer components. Geometry and
tangential-motion terms then contribute to a profile score. Rolling uses a
0.02 m/s motion scale; slipping uses the broader 0.15 m/s scale. Other fixed
assumptions include a 10-degree normal scale, friction coefficient 0.7, force
scale 0.5 N and moment/joint scales 0.03 N m. These are engineering assumptions,
not parameters learned from this evaluation.

A **hidden Markov model (HMM)** carries past mode beliefs forward, preferring
some continuity while allowing switches. It uses only current/past data, with
no backward smoothing or future terrain prediction. The contribution of a
5 ms observation is reduced using an assumed 20 ms correlation time, since
the available cues share state and observer history. A special transition
calculation allows the preceding interval's force to come from both the
exiting and incoming family while scoring rolling/slip motion only at the
incoming endpoint. This addresses “old load in a recent interval, new support
now” explicitly; it remains an endpoint-geometry approximation to that history.
Before reporting a support set, rolling and slipping beliefs for that same set
are added together, giving eleven support choices including unknown. Splitting
belief between two motion hypotheses does not itself discard that support set.

For each mode, alternative complete-fit scores are combined without rewarding
a mode merely for having more candidates. Reported physical points/forces
come from one complete fit, rather than mixing independently chosen components.
Its point covariance describes only the small conditional shortlist. Neither
that covariance nor the normalized HMM numbers establish full-surface
uncertainty, unique forces or calibrated physical probabilities. This method
is **not a particle filter**: it does not maintain and resample a cloud of
continuous contact particles. It also continues to use the momentum observer.

### Completed comparison and decision

On the same **23,423 dominant-positive-pressure rows**, unknown and pair outputs
count as mistakes when the reference label is a dominant singleton. The first
numeric column below includes every such mistake, not only wrong families:

| Method | Total primary mistakes | Wrong singleton | Unknown | Pair output |
| --- | ---: | ---: | ---: | ---: |
| Existing accepted/fallback policy A | 124 | 124 | 0 | 0 |
| New frame evidence, without history | 305 | 62 | 204 | 39 |
| Temporal model without transition-specific evidence | 646 | 147 | 241 | 258 |
| Primary transition-aware HMM | **564** | **140** | **223** | **201** |

Thus remembering modes does not automatically improve the primary decision.
Transition-specific evidence helps relative to the no-edge temporal control,
but this HMM is worse than both A and its own frame-only control on that metric.
It fails **six of sixteen gates**: pooled primary error reduction, each of the
three starting-phase error comparisons, high-confidence wrong count, and
maximum point distance. Even at reported confidence at least 0.8, it makes
150 **nonunknown** mistakes: 53 wrong singletons and 97 false pairs, versus
A's 124 total. The registered covered-confidence metric excludes unknown;
156 confident unknown outputs are reported separately and remain primary
mistakes. **Do not adopt this version.**

Other metrics show limited benefits and must retain their denominators:

- On **23,894 loaded rows**, the full active-family-set comparison improves
  from A's 595 mistakes to 582: only **13 additional correct rows**. Set Brier
  score improves **0.049803→0.037896**. Brier measures probability-vector error
  against recorded labels; a lower score can coexist with worse dominant-mode
  decisions and does not prove calibration outside these episodes.
- On **22,999 exactly matched finite-singleton rows**, point RMS improves
  **2.54550→2.22954 mm**, while maximum distance worsens
  **26.90764→29.45375 mm**. HMM finite-singleton coverage is **98.19%** of primary
  rows. Wrong-family point errors are retained; missing unknown/pair points
  are reported through coverage, not assigned zero distance. These matched
  maxima are not A's maximum over every original primary row.
- All **71 defined pressure transitions** are acquired. HMM median absolute
  latency is 5 ms and p95 is **40 ms**, versus A's **20 ms** p95. HMM false support
  changes fall from frame evidence's 158 to 97, but A has only 30. Much of that
  frame-to-HMM reduction removes unknown transitions; wrong singleton toggles
  increase from 18 to 27. “Smoother” therefore needs a specified comparison.

A separately sealed **post-result diagnostic** explains the tradeoff without
changing parameters or gates. The HMM recognizes **453 of 471** loaded pair
rows, but relative to A it gains only **26** dominant-singleton decisions and
loses **466**. Those pair successes almost offset the singleton losses in the
full-set metric; they do not rescue the failed primary result.

The +0.3-rad episode contains **197 of 201** false pair outputs. Its longest
constant false-pair spell spans **15.725–15.765 s**, nine 5 ms samples counted
as **45 ms** of sampled disagreement. The HMM retains shell A+B while pressure
supports shell B; frame evidence already selects shell B at both ends. This
is consistent with temporal retention contributing at that event, without
isolating a dwell parameter or proving one cause for all mistakes.

The labels remain sampled positive normal pressure from the final 1 ms solve,
not every force-bearing body or first physical touch. I-68/I-69's qualification
is retained without relabeling old episodes or restarting solver work.
These are retrospective results on three already inspected starts, not unseen
terrain validation or evidence of improved balance/tracking. Independent
recurrence and force-QP checks support numerical correctness; they do not
convert failed scientific gates into acceptance.

After I-70, the decision was to keep the live baseline. An existing-log review
could first identify which measurement terms and temporal
preferences produce the wrong, unknown and pair outputs. Possible revisions
include simpler confidence-aware handoffs, better justified transition models,
or different contact/slip likelihoods. A particle filter could retain richer
point alternatives, but would still inherit measurement-model and observability
limits. None is a proven next improvement, and no new solver or hardware work
is implied by these options. The user then authorized only the bounded stopping
ablation in Section 15; those earlier options are not adopted or automatically
continued after its stopping decision.

The [I-70 record, results and reproduction](iterations/2026-11-27/temporal-contact-modes/README.md)
preserve the protocol, rejected candidate, source snapshots and evidence.
The opt-in implementations are [contact profile models](../src/spherical_wheel/shadow_contact_models.py)
and [causal temporal filtering](../src/spherical_wheel/temporal_contact_filter.py).

## 15. I-71: the endpoint-pair ablation and stopping decision

The user approved one bounded experiment to distinguish a simultaneous
two-family endpoint estimate from two families contributing during the previous
5 ms interval. It replays the same three saved episodes. There is no new
driving, force fitting, nonnegative least-squares solve, geometry expansion,
noise-scale search, controller change or solver investigation.

The restricted estimator has **nine endpoint modes**: four singleton families,
each rolling/slipping, plus unknown. It cannot emit a simultaneous endpoint pair.
The original two-family **transition-interval edges remain available** when
switching between singleton endpoints. Thus a recent interval may contain
exiting shell A and incoming belt A force even when the reported current
endpoint is only belt A. This does not make that force history directly measured;
the same endpoint-geometry approximation and likelihood assumptions remain.

All original node/edge costs and complete-fit candidate points are frozen.
Removing pair modes conditions the prior onto allowed endpoints. Each allowed
mode keeps its original diagonal holding probability exactly; remaining
off-diagonal jump probabilities are redistributed proportionally among allowed
destinations. Dwell-time parameters are not tuned. The smaller graph changes
expressivity, prior odds and jump destinations, so this is not an isolated
dwell-time experiment. New beliefs can choose different existing complete fits;
evaluation therefore copies fresh I-71 point outputs instead of reusing I-70's
selected HMM points.

The exact I-70 masks, metrics and sixteen adoption gates are reused. A separate
continuation decision requires the primary restricted edge-HMM to make strictly
fewer pooled dominant-singleton mistakes than its matching restricted frame
control, with no phase regression; missed transitions, reverted attempts and
false support changes must not increase, and absolute latency p95 must be at
most 50 ms. These eight checks are a stopping rule, not relaxed adoption gates.
All inference outputs are sealed before evaluation truth is opened.

On the unchanged **23,423 dominant-positive-pressure rows**:

| Restricted I-71 method | Total primary mistakes | Wrong singleton | Unknown | Pair output |
| --- | ---: | ---: | ---: | ---: |
| Matching frame evidence | 303 | 62 | 241 | 0 |
| No-edge temporal control | 492 | 166 | 326 | 0 |
| Primary transition-edge HMM | **425** | **155** | **270** | **0** |

For comparison, frozen N/F/A still have 412/109/124 mistakes, and I-70's primary
HMM has 564. Removing endpoint pairs reduces the HMM total by 139, mainly in
the +0.3-rad episode. It does not make history beneficial against its own frame
control:

| Starting phase | Restricted frame mistakes | Restricted primary HMM mistakes |
| --- | ---: | ---: |
| -1.0 rad | 56 | 83 |
| +0.3 rad | 110 | 160 |
| +0.9 rad | 137 | 182 |

The estimator fails **four of eight continuation checks**: pooled improvement
and all three phase nonregression comparisons. It also fails **seven of sixteen
adoption gates**. The recorded decision is **STOP THIS HMM VERSION**. There is
no post-result dwell/weight tuning or live adoption. This stops this candidate,
not the original momentum observer or gain-scheduled LQR.

All **471 true pair-label rows** remain in the full **23,894 loaded-row** domain.
The restricted model deliberately cannot match them; it has **896** full-set
mistakes, equal to 425 dominant-singleton mistakes plus those 471 pair misses,
versus A's 595. Set Brier is **0.063652**, worse than A's **0.049803**. In the
unchanged metric schema, `representable` and `unsupported_truth_count` refer to
the original eleven-support-set evaluation bank: singleton/pair categories are
representable, while three-or-more-family sets would be out of that bank.
The restricted model's 471 pair misses are reported separately, not removed
from the denominator or relabeled as evaluation-unsupported truth.

Unknown remains a primary mistake and never provides confident coverage. At
reported support confidence at least 0.8, the restricted HMM covers **97.78%**
of primary rows and makes **76 nonunknown mistakes**. Passing that particular
confidence check does not rescue its 270 unknown mistakes or establish calibrated
physical probabilities.

Partial point and timing results retain their comparison conditions:

- On **23,153 exactly matched finite-singleton timestamps**, current A-to-HMM
  point RMS improves **2.61048→2.32530 mm**, but maximum distance worsens
  **26.90764→29.45375 mm**. HMM point coverage is **98.847%**; A is available
  on every matched row. Wrong-family singleton errors remain included. I-70's
  point comparison used a different set of 22,999 timestamps, so its RMS is
  not a directly matched before/after result for I-71.
- All **71 defined pressure transitions** match, with zero misses and absolute
  latency p95 **40 ms**. The HMM has ten reverted attempts and 85 false support
  changes versus matching frame evidence's seventeen and 156. A still has
  thirty false changes and 20 ms p95. This is a limited comparison benefit,
  not evidence of improved physical tracking or an overall timing solution.

The result supports a narrow conclusion: removing endpoint pair states reduces
I-70's dominant-mode errors, but is insufficient. Matching frame
errors barely change, 305 to 303, and temporal inference still regresses in every
phase. The combined observation model and temporal behavior remain inadequate
for the registered goals. This experiment does not isolate force likelihood
from geometry and velocity terms, prove all temporal estimation methods fail,
or show that a particle filter would solve the ambiguity.

The [I-71 record and reproduction](iterations/2026-11-27/endpoint-pair-ablation/README.md)
retain the unchanged costs, restricted graph, refreshed point outputs, failed
gates and stopping decision. These are retrospective pressure-label comparisons,
not unseen terrain validation, complete force-routing truth or hardware evidence.
The live LQR/observer/support geometry/feedforward/short preparation pipeline
remains selected. Solver work stays parked; no hardware or camera additions are
part of this completed ablation.

## 16. I-72: geometry-first point selection, with a mixed spatial benefit

After stopping the HMM version, the user authorized one simpler selector. I-60's
measured-velocity evidence helped identify families, but freely selecting a point
to fit that evidence produced point-distance peaks. I-67 showed nearby usable
physical points already existed in the bank. I-72 asks whether geometry can
choose the representative point first, leaving velocity to compare families.

For each of the four families, choose the original eligible physical candidate
closest in squared 3D distance to the **native observer equivalent point**.
Equal-distance ties use the smallest original candidate ID. This anchor comes
from the existing momentum-observer/support-geometry result, not a true contact,
Nalt or terrain map. Native family identity is not provided to point selection
or ranking; it is used only by the separate native fallback. The equivalent point
can itself be biased or interior during multiple contacts, so nearest-to-anchor
does not mean nearest-to-truth.

Then call the exact frozen I-60 ranker on those representatives, using all old
normal, moment and measured-velocity terms, scales and acceptance rules. The
primary score is fused; VG, normal plus velocity, is secondary. A physical point
is selected as a complete candidate, rather than choosing score terms from
different points. There is no HMM, new force fit, NNLS solve, threshold search,
new candidate geometry or physics rollout. The small NumPy-only
[geometry-first module](../src/spherical_wheel/geometry_first_contact.py) is
retained as opt-in research code and is never imported by the live controller.

The primary policy **C** accepts the new fused family and its physical point
only when the unchanged I-60 rules accept it. Otherwise it retains **both** N's
original family and N's equivalent point. It does not move N's point onto another
body by relabeling it, substitute a physical Nalt point, or reuse an old HMM's
point output. A same-family accepted update still uses the newly selected
physical point. All three inference outputs are sealed before evaluation truth
is read.

On the same **23,423 dominant-positive-pressure primary rows**:

| Policy | Family mistakes |
| --- | ---: |
| Native N | 412 |
| Old raw fused F | 109 |
| Old accepted/fallback A | 124 |
| New geometry-first raw fused | 118 |
| New geometry-first raw VG, secondary | 117 |
| Primary C: new fused accepted, else N | **127** |
| New VG accepted, else N, secondary | 126 |

C's phase counts are **14/67/46** at starts -1.0/+0.3/+0.9 rad; A's are
**14/64/46**. C gains six correct decisions and loses nine relative to A.
It preserves **286 of 294** old useful corrections, losing eight, and repairs
**one of six** old harmful overrides and one of eighteen old accepted-wrong
rows. New accepted fused proposals contain sixteen wrong-family rows out of
6,848, versus N's 301 errors on exactly those rows. These subset counts do not
replace C's full-domain result or establish calibrated confidence.

New acceptance drops by **54**, from 6,902 to **6,848**. The ambiguity/motion
denominator stays fixed to the old I-60 eligibility rules: original at least two
valid families, measured excitation at least 0.02 m/s and primary truth. On those
**7,970 rows**, acceptance falls **86.5997%→85.9222%**; on all primary rows it
falls **29.4668%→29.2362%**. Both acceptance gate lines fail, but they share a
numerator and are explicitly redundant constraints, not independent evidence.
No new domain is selected after seeing which representatives are accepted.

The full-primary point result is the useful spatial finding. Every policy below
has a finite point on exactly the same **23,423 rows**, with wrong-family points
and native fallback rows retained:

| Policy | RMS, mm | p95, mm | Maximum, mm |
| --- | ---: | ---: | ---: |
| Native N | 3.136094 | 7.388477 | 26.907642 |
| Old A | 2.759063 | 5.797002 | 29.842859 |
| Primary C | **2.909967** | **6.342826** | **25.565903** |

C passes all registered point gates against N, including **100% coverage**.
Against A, however, it has worse RMS and p95 while improving the maximum. Thus
“better point estimation” must identify the statistic and comparison. These
distances use the raw sampled **dominant-family pressure centroid**, not I-60's
raw equivalent-point truth target; do not substitute the older approximately
3.134 mm native RMS from that other target. Missing C on a fixed N reference
row would fail comparison rather than shrink the point denominator.

At the fixed bad **35.205 s** event, C still assigns shell B while pressure
supports belt B. Its point distance falls from A's 29.84286 to **25.56590 mm**,
but N is **15.15505 mm**. The smaller peak does not repair identity. At the
repaired old harmful row, **+0.9 rad, 12.555 s**, raw new fused still chooses
shell A instead of pressure-labeled belt A despite a point just **0.22978 mm**
from the reference. The unchanged acceptance rule abstains, so C correctly
retains native belt A and its 0.54945 mm equivalent-point distance. A very close
point can still identify the wrong material surface.

All **471 mixed-pressure pair rows** remain in the full **23,894 loaded-row**
metric. This single-family selector cannot match them: C has **598** full-set
mistakes, equal to 127 primary mistakes plus those 471 pair misses, versus
A's 595. It is not a general multicontact estimator. The five fixed anchors
and every old harmful row are retained in the evidence. Descriptive timing
matches all 71 pressure transitions, with zero misses, p95 absolute latency
20 ms, 22 reverted attempts and thirty false switches; A has twenty reverted
attempts and thirty false switches. Timing is not a new acceptance gate.

The configured selector fails **four of ten gates**: pooled identity, the
+0.3-rad identity comparison and the two redundant acceptance-coverage checks.
The decision is to **reject this fixed selector without tuning or secondary
winner substitution**. The point findings are retained as progress; they do
not override the registered decision. Passing all ten would only have qualified
a later validation proposal, not live adoption.

There are **39 selected new component contract tests**: sixteen core, six
consumer, four input and thirteen evaluation tests. The thirteen include the
earlier twelve evaluation contracts plus the final consumer-alias checks;
stage counts and nested subchecks must not be added. Frozen I-70 helper tests
are reused evidence, not new tests or the full repository suite. Reported
isolated replay reproduces 237 arrays across all 26,403 saved frames; this is
numerical reproducibility, not additional physical trials. Independent checks
are documented separately in the iteration evidence.

Four separate independent-verifier contracts also pass, giving **43 new focused
contract functions** in total. Independent choices, masks, IDs, flags, physical
points and fallback match all 79 fields per case; the largest numeric difference
is 2.22e−16. Its initial reference used infinity for an unavailable distance
where the production API uses NaN. Both stages are retained; correcting that
diagnostic sentinel changes no selector, score, threshold or scientific output.

The [I-72 record and reproduction](iterations/2026-11-27/geometry-first-contact/README.md)
retain both the geometry gains and the failed identity/coverage conditions.
These are three previously inspected trajectories, with last-1ms pressure labels
sampled every 5 ms. There is no demonstrated new balance/tracking improvement,
unseen validation or independent sensing. The selected live LQR, momentum
observer, support geometry, feedforward and short preparation remain unchanged.
I-71's HMM stopping decision remains in force; solver investigation is parked,
and this result adds no camera, hardware or new controller direction.

## 17. I-73: fresh S-path motion, with mixed effects and incomplete settling

The user approved an S-shaped or earlier figure-eight route. I-73 deliberately
uses a **new S** with three seconds initial hold, 32 seconds of smooth quintic
progress, and ten seconds at the final fixed goal. Geometry is
`origin + R(113°) [1.2u, 0.14 sin(2πu)]` metres. Start origin is
`[−2.4, 10.0]` m; initial robot yaw is 45°. Requested initial ground-relative
phases are −1.0, +0.3 and +0.9 rad; the common placement routine adjusts the
literal shaft angle for the local normal. No per-method reference reanchor,
gain tuning, threshold tuning or reset occurs after placement.

The original LQR, momentum observer, native support-force/load/normal estimates,
gain routing, holding torque, 120 ms incoming preparation, fade and final caps
remain. N uses native inferred records. A uses the original I-60 accepted fused
physical point/family, otherwise exact native fallback. C uses the frozen I-72
geometry-first fused point/family, otherwise native fallback. The selected
record contains geometry only, **no invented force or load shares**. It replaces
only the argument to the stateless rolling least-squares calculation.

This intervention changes joint velocity references **and** rolling belt
feedforward. Joint references enter LQR feedback errors, so it is not a pure
additive feedforward test. Native load/gain routing remains a possible source
of limitation; this is not a full estimator replacement. At exactly zero
desired velocity, the original branch bypasses rolling selection. Final hold
therefore tests arrival and retained history, not new contact-selector commands.

All nine fresh Gazebo/DART runs complete 45 seconds with no declared physical
failure. The same flat gain-cache bytes, five-millisecond feedback, one-millisecond
physics, and `[1.5, .6, .6 N m, .3, .3 m/s]` caps are retained. The method sees
exact simulated q/v and previous actual held command, plus observer outputs and
known robot geometry. Terrain truth is used for offline site choice/common
balanced placement and evaluation, never read during the guarded command.

| Requested start phase | Native N moving timed XY RMS | Velocity A | Geometry + velocity C |
|---|---:|---:|---:|
| −1.0 rad | 47.31 mm | 44.39 mm | 45.38 mm |
| +0.3 rad | 22.85 mm | 27.05 mm | 27.53 mm |
| +0.9 rad | 23.37 mm | 23.53 mm | 23.47 mm |

C improves −1.0 tracking, regresses at +0.3, and changes little at +0.9.
At −1.0 its late `[29,45]` s world-vertical angular speed peak grows from
0.1515 to 0.9714 rad/s. At +0.3 its final position error grows 7.02→28.42 mm;
at +0.9 it is 44.12 versus 41.41 mm. No method has a uniform win.
Native −1.0 has the largest moving RMS on this S, unlike some earlier favorable
figure-eight results. Phase ranking depends on the tested task; this experiment
changes both route and site and cannot isolate which caused the ranking change.

The strict settling condition requires all of the following at **every actual
state sample in final `[43,45]` s**: distance from the fixed goal ≤20 mm,
XY speed ≤0.02 m/s, absolute physical world-vertical angular speed ≤0.05 rad/s,
and angle between actual/reference up vectors ≤2°. The whole ten-second hold
is also searched for a simultaneous sustained two-second entry and later exit.
None of the nine achieves either settling measure. All nine exceed the rotation
criterion. The selected controller has **free heading**, so residual yaw is not
proof of a fall or a bad lean reference.

Do not confuse this with failure to return. At −1.0, final position errors
N/A/C are **4.86/1.93/1.79 mm**, but all retain excess translational speed and
rotation. At +0.3, N and A meet the other three final-window criteria and fail
only rotation. Position, balance, yaw and velocity are separate observations.
World-vertical angular speed is `R(q) ω_body`; it is not an Euler yaw derivative.
Absolute body tilt and body-to-reference up-vector error are also different.

All 101 setup/initial-state/reference contracts pass. C has **1.040/1.525/0.100 s**
of direct reference intervention, meeting the predeclared minimum; +0.9 exposure
is especially sparse. This compares native/selected rolling references on the
same current state, not a complete native command after preparation/clipping.
Twelve of 36 primary C checks fail, including all three settling checks and late
rotation regressions, with additional +0.3 tracking/attitude regressions.

The site-selection history matters. An original proposal and two fixed 25-site
grids fail the initial 8° maximum-facet screen. Before physics, that map-only
screen is explicitly revised to 12°, selecting the already inspected least-steep
site: 11.288° corridor maximum, 75.69 mm relief and at least 1 m projected rock/
lava clearance. It is **moderate faceted Mars ground**, not flat or a passed
8° screen. All failed proposals remain in the record; no controller outcome
was used to pick the site or relax the screen.

Verification includes eighteen adapter/runner contract functions and exact native
moving/stationary command/history identity; four unique route contracts; limited
feature/ranker parity on 39 old states; and 22 final evaluation contracts
(inclusive of the earlier 21). A verifier source/input-map lookup is corrected
before the first outcome evaluation. Media previews initially fail because
native saved rollouts encode float32 while precision files retain float64;
all 36 cast checks match, and corrected videos render the full-precision
recorded poses. These setup stages, the fixed source/gate seals, all nine cases,
comparison plots and unsuccessful decisions are preserved. Counts are scoped,
not the full repository suite.

**Decision:** keep the original selected controller/observer/feedforward and
retain A/C as experimental tools. Do not promote secondary A after seeing the
outcomes or reverse I-72's failed estimator screen. One deterministic new S
per method/phase is not general multi-contact validation or a statistical
replication study. The experiment does not establish the complete physical
cause of every correction. It shows that this rolling-contact change alone
has not produced a robust gain across the tested configurations.

The [I-73 record, PDF, full-hold videos and reproduction](iterations/2026-11-27/contact-reference-control/README.md)
contain the evidence. Solver investigation, HMM tuning and camera work remain
outside the selected next step; no hardware result is claimed.

## 18. I-74: heading hold helps some stops but exposes important limits

The user explicitly approved baseline versus baseline plus bounded heading
hold on the same three S-path starts. This tests an **existing option**, not
a new controller family or estimator. Native N retains the selected defaults.
H sets `heading_reference='start'`, `heading_actuation='shells'`, heading gain
0.2 N m/rad, rate damping0.06 N m s/rad, helper motor-torque cap0.15 N m and
horizontal reaction budget0.05 N m. The actual initial yaw is latched once and
is the target throughout the entire45 s, including motion and final hold.
Heading error used by the helper is clamped to±0.5 rad. Raw pointing error
is not clamped in evaluation or on-screen displays.

All other selected components remain: original flat LQR/gain bytes, momentum
observer and geometry support locator, inferred contact loads/normal/gain
routing, rolling and holding feedforward,120 ms incoming preparation, fade,
and final caps `[1.5,.6,.6 N m,.3,.3 m/s]`. Exact I-73 S/site/timing are reused;
no new terrain search, simulator-force control input, gain design or contact
selector is added. Six fresh Gazebo/DART runs complete; all 95 setup checks pass.
Each native recording reproduces46 shared original numerical arrays byte-exactly.

| Requested phase | Moving XY RMS N→H mm | Final XY error N→H mm | H final absolute heading error |
|---|---:|---:|---:|
| −1.0 rad | 47.31→24.38 | 4.863→0.155 | 2.67° |
| +0.3 rad | 22.85→24.00 | 7.018→2.868 | 56.40° |
| +0.9 rad | 23.37→33.69 | 41.410→53.460 | 91.42° |

H−1.0 and H+0.3 pass the final two-second simultaneous position/speed/world-z
rotation/up-vector attitude criteria. Their first sustained two-second entries
start at 35.480 and 35.455 s. Only−1.0 also meets the added≤10° heading tolerance.
Thus **stopping near the goal and holding the correct heading are separate
achievements**. H+0.9 is nearly motionless at the wrong goal offset/heading.
The three native runs retain their original incomplete settling.

Heading-error RMS over 3–45 s, N→H, is 47.09→46.55°,116.24→34.09° and
104.04→82.12°. Late physical absolute rotation over 29–45 s falls
68.88→65.79°,202.21→65.52° and 356.28→37.71°. This integral uses
`∫|[R(q) ω_body]_z| dt` with actual timestamps. It is not an Euler-yaw derivative,
nor does it guarantee a smaller instantaneous rotation peak. Wrapped pointing
error also cannot reveal all extra full turns; unwrapped yaw is shown separately.

The fixed screen requires20% improvements in both heading metrics at every
phase and nonregression in tracking, lean/tilt, speed,50 ms acceleration,
rotation peaks, saturation fractions, normalized request excess and command
steps. Twelve of 66 checks fail. −1.0 does not achieve either20% heading benefit,
and worsens peak absolute tilt/late rotation speed/unclipped request excess.
+0.3 improves total rotation but regresses lean/rotation-speed/command-step
peaks. +0.9 improves heading metrics but worsens tracking. All actual applied
inputs respect their caps. The four/five-condition settling measures are
descriptive and cannot replace the predeclared all-phase comparison.

Why can the helper stop acting while heading remains wrong? It spins a
sufficiently unloaded shell so the motor's reaction has a world-vertical
component. Its authority changes with carrier phase and inferred support.
At both 35 and 45 s in H+0.9, neither estimated shell is ≤5% of total load, and
the shell-axis vertical lever magnitude is 0.0653, below the existing0.12 cutoff.
The helper therefore commands zero despite approximately −91.4° raw heading
error. This is a concrete limit of **this helper's policy**, not proof the robot
has no possible yaw strategy in that configuration. At +0.3 the helper stays
eligible and commands about 0.05074 N m to each shell at 45 s despite −56.4° error;
not every offset is caused by that eligibility switch. The full physical
reasons need a separate matched investigation.

A bounded posthoc command ledger finds the large −1.0 H demand at 16.670 s.
The recorded rolling joint-speed references are about −6555/−23638 rad/s for
shaft/shell A, versus actual+.322/−6.999 rad/s. LQR joint-velocity error terms
produce roughly−1498/−1893 N m. Total request is approximately
`[−1498.545,−1892.619,−61.216,0,0]`; final applied input is
`[−1.5,−.6,−.6,0,0]`. Heading's own contribution is only −0.070819 N m on shell B.
Rolling feedforward/preparation/fade deltas are zero in that row. Therefore
the enormous algebraic demand enters through **rolling joint-speed references
and LQR velocity feedback**, not direct heading torque. The huge reference is
one 5 ms row in the fixed context; ordinary references return at 16.675 s.

Clipping fraction alone hides that severity: −1.0 N/H clip on0.556%/0.733% of
held intervals, yet normalized request-excess RMS grows0.1929→34.8845. The
separate magnitude guard catches it. The giant values are **requests**, not
actual motor torques. Ledger/block reconstruction residuals are ≤2.274e−13.
Contact-Jacobian/authority conditioning was not logged; a near-singular rolling
map is a hypothesis, not a proved physical explanation from this audit.

Twelve focused runner/telemetry functions pass, including exact instrumented
versus original N/H commands, diagnostics and history. Twenty-three final
evaluation functions pass, inclusive of an earlier 21-stage execution. Existing
media/package contracts are reused; one new heading-target/wrap media check
is added. Source review corrects an evaluator field alias and preserves the
raw-versus-used-error media distinction before outcome/pose reads. These are
not physical failures or full-repository-suite counts. The posthoc algebraic
identities are checks of saved equations, not additional unit tests.

**Decision:** keep original N selected and H as an experimental option. The
improved stopping is real progress; it does not establish robust all-phase
heading regulation. There is no post-result parameter sweep, default promotion,
new estimator, solver change, camera or hardware result. All full-hold videos,
positive results, regressions, command ledgers and reproduction inputs are in
the [I-74 record](iterations/2026-11-27/heading-hold-control/README.md).

The user subsequently clarifies the intended heading objective: **face the
direction of desired trajectory travel**, rather than preserve starting yaw.
I-74 tested the latter; it is not evidence of tangent-heading performance.
The proposed moving target is `psi_d = atan2(vy_desired, vx_desired)`, using desired motion,
not the measured drift direction. Keep the last valid direction at a stop,
unwrap/filter/bound target changes and include a desired turn-rate reference.
The current helper damps absolute world-z rate; it does not yet track a
trajectory yaw-rate reference. A reversal needs a declared choice between
turning around and driving backward. Current S initial tangent is149.24°,
versus initial body yaw45°, so fair startup alignment is a real design choice.
At that clarification, implementation and testing remained proposed. The later
authorized I-75 below tests the S-path tangent with aligned startup and a
declared stop policy; it does not change the I-74 result.

For presentation terminology, **holonomic constraints** are configuration
relations such as `f(q,t)=0`. Nonholonomic rolling restrictions constrain
velocities and cannot in general be integrated into such position relations.
The mobile-robot shorthand **holonomic/omnidirectional base** concerns available
chassis velocities: independent planar translation and yaw rather than just
reaching arbitrary destinations over time. These are different description
levels. A path-facing heading target does not impose a new physical constraint
or require a holonomic base; a nonholonomic car also faces its path tangent.
The author's [Modern Robotics §2.4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/2-4-configuration-and-velocity-constraints/)
and [§13.1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-1-wheeled-mobile-robots/)
explain the distinction.

For this robot, say **designed for omnidirectional translation, with
configuration-dependent heading authority**. Current rolling allocation solves
XY contact equations and handles yaw separately. Neither moving sideways nor
the I-74 helper failure establishes a complete holonomic/nonholonomic
classification. A formal claim needs the full rolling/contact constraints and
coupled kinematic/dynamic authority, including balance and internal motion.
Do not equate a weak heading controller with a mechanical impossibility, or
count five actuator commands as proof of three independently controlled chassis
motions. The selected baseline, prior results and parked work remain unchanged.

## 19. I-75: face the path tangent, with worse position tracking

**Question and intervention.** The user wants the platform to point in the
planned direction of travel rather than hold initial yaw. Six new Gazebo/DART
runs compare native N and a result-owned T adapter at phases −1.0, +0.3 and
+0.9 rad. Same fixed moderate Mars site, S path, 5 ms control /1 ms physics and
45 s episode: 3 s hold, 32 s motion, 10 s final hold. Original gains/LQR,
momentum observer, support/load/normal/gain estimation, rolling/holding
feedforward, preparation and final `[1.5,.6,.6 N m,.3,.3 m/s]` caps remain.
No camera, new contact estimator, solver or dynamic contact forecast enters.

**Fair initialization.** Both N and T use yaw argument 149.242843°, the initial
geometric tangent. Paired q/v are exactly equal; all actual initial heading
errors are approximately .04292°. These native data are new matched baselines,
not numerical replays of the old 45° starts. Comparing old and new native
numbers as a controlled method effect would confound initial orientation.

**Heading reference at rest.** Desired heading is the analytic S-path tangent,
113° + atan2(2π*.14*cos(2πu),1.2), with quintic progress u through the motion.
It is defined even when speed is zero and retains the endpoint tangent in the
final hold. Its derivative supplies desired turn rate. Raw=command throughout:
no active reference governor or shaping lag. Sampled peaks .231862 rad/s and
.0692701 rad/s² pass the registered .35/.5 reference-design guards; these are
not actuator-feasibility guarantees. No progress reversal occurs on this S, so
a general turn-around versus backward-driving policy is not established.

**Measured rate.** With body-forward vector h=R[:,0] and
hdot=omega_world×h, exact Euler heading rate is
(hx*hdot_y−hy*hdot_x)/(hx²+hy²). Projection norm²≤1e−8 disables the helper with
an explicit invalid flag. Physical world-z angular speed is separately logged;
on a tilted body it is not substituted for the Euler derivative. T retains
helper gain .2, damping .06, cap .15 N m, horizontal reaction budget .05 N m,
load/lever eligibility and ±.5 rad used-error clamp. It damps rate error relative
to the planned turn, rather than damping only absolute world-z rotation.

**Known scope before results.** Native LQR angular-velocity references stay
exactly zero and rolling allocation handles translation only. T is an overlay,
not a complete coordinated planar-pose controller. Native rate feedback may
oppose intended turns. Full consistent angular/rolling/LQR reference changes
would be another intervention, especially with tilted world-up lean references.
A negative overlay result does not establish mechanical impossibility or a
holonomic/nonholonomic classification.

| Phase | Heading RMS N→T, degrees | Euler-rate-error RMS N→T, rad/s | Moving XY RMS N→T, mm | Final XY N→T, mm |
|---|---:|---:|---:|---:|
| −1.0 | 78.26→9.43 | .20181→.06997 | 19.66→33.82 | 3.11→81.93 |
| +0.3 | 96.52→22.87 | .11068→.11209 | 18.07→24.14 | 11.77→56.99 |
| +0.9 | 94.45→23.61 | .36201→.16983 | 20.08→27.01 | 41.91→26.11 |

Heading/rate metrics use 3–45 s including terminal state; moving XY uses timed
reference over [3,35), not nearest geometric path distance. All six complete,
finite and bounded. All 212 setup checks pass; **45/60 control checks pass**.
Every phase improves heading RMS by at least 20%; rate RMS passes 2/3. Every
moving XY RMS worsens. Additional failed margins include lean, position peaks,
acceleration, Euler-rate peak, clipping-excess magnitude and command steps.
No gates or parameters change after outcomes. Status **FAIL_TANGENT_SCREEN**.

Only +0.3 N passes the original four simultaneous final-2 s settling criteria;
no T does, and no case passes the five-condition version adding ≤10° heading.
Final T heading errors are 5.41/17.68/7.46°. −1.0 T is almost stationary about
81.93 mm off goal. Better pointing or little final motion does not establish
successful goal return. Actual helper activity is substantial in all T runs.

**Command spike, algebraic source.** A sealed bounded posthoc audit reconstructs
ledgers at each maximum normalized clipping excess and fixed ±25 ms context.
In +0.9 T at 15.515 s, shaft/shell-B rolling references −74.107/+206.791 rad/s
versus actual +3.510/−7.594 generate LQR joint-rate blocks −17.740/+17.401 N m.
Requested motors `[−18.290,.790,17.551]` clip to `[−1.5,.6,.6]` N m. Heading
adds only `[0,.127,0]` N m; rolling additive feedforward/preparation/fade are
zero at that row. Thus the large demand enters through rolling references and
LQR velocity error, not direct helper magnitude. This is an algebraic source,
not the complete physical cause or proof of a contact-Jacobian singularity.
All actual caps hold. +0.9 request-excess RMS rises .00670→.39975 despite
any-channel clipping occurring only .200%/.2556% of N/T held intervals.

All raw/feedback angular refs verify zero. Rate-block/helper motor-vector
opposition is descriptive and does not establish net physical yaw conflict.
At 35/45 s −1.0 T has no eligible free shell and lever ≈.0138, while +0.3 T still
has an eligible free shell with ≈.07 N m helper (35 s held; 45 s emitted but
unheld). Not every remaining offset can
be attributed to loss of helper availability. No new physical mapping or
causal intervention is performed in this audit.

**Verification and decision.** Five reference functions, twelve adapter/runner
functions (four identity subtests included) and final 28 evaluation functions
(inclusive of earlier 27) pass. Seven media functions include five reused and two new;
six restore functions are reused. These are scoped checks, not the repo suite.
Preserved reference-loader, venv-launcher and draft docstring failures precede
physics/outcome analysis and do not hide failed physical episodes. Original
83-source/17-input/48-output bindings stay unchanged. Posthoc algebraic
identities are not extra software tests. Two post-encode video decode failures
are preserved; separate sequential recovery verifies all 2,703 existing frames
and unchanged encoded bytes, with no rerender or physics. Exact decoder resource
cause remains unconfirmed. Sources, compact outcomes, PDF, full videos and
portable restoration are in the
[I-75 record](iterations/2026-11-27/tangent-heading-control/README.md).

Retain original N as selected; T remains experimental. Preserve both the
heading progress and tracking/stopping/command regressions for presentation.
A full coordinated heading reference remains proposed and untested. Do not
quietly promote the overlay or restart parked solver/HMM/PF work.

## 20. I-76: broader route comparison supports a limited figure-eight benefit

**Question.** The user believes facing planned travel may help more generally
and asks for more trajectories. Keep the I-75 helper settings and original
LQR/observer/contact feedforward unchanged; broaden geometry without tuning.
Nine matched route/phase pairs compare native N with trajectory-heading T.
The selected live controller stays N. T is an opt-in experiment, not a replacement
contact estimator or dynamic contact predictor.

**Inputs and design.** Fixed site anchor[-2.4,10]m, rotation113°, quintic progress,
3 s initial/10 s final hold,5 ms control/1 ms Gazebo/DART physics. Straight uses
[1.2u,0], arc[.6sin(pi*u/2),.6(1−cos(pi*u/2))], both32 s motion/45 s total.
Eight uses[.5sin(2piu),.25sin(4piu)],120 s motion/133 s total, with local origin
offset[.5,0]m. Both N/T start facing their geometric tangent: yaw113° for
straight/arc,158° for eight. Initial q/v/last input match exactly per pair.
These are fresh baselines, not old S recordings. Eight starts/ends at its
crossing with a regular tangent; it is not a stop/reversal at that crossing.

Raw and command heading coincide. Exact Euler-heading-rate feedback follows
the planned derivative, with original .2/.06 gains, .15Nm helper cap and .05Nm
horizontal reaction budget, free-shell/lever eligibility and used-error clamp.
Planned rate peaks0/.09204/.29677rad/s meet the same .35/.5 rate/acceleration
guards. Planned accumulated heading variation, sampled over4097uniformu, is
about0°/90°/540°; eight has zero net heading change. Its slower schedule does
not make all routes equally difficult. Native LQR angular refs stay zero and
rolling allocation translation-only, as in I-75. Full reference coordination
remains untested.

**Terrain boundaries are explicit.** Straight/arc pass the original moderate
12°facet/80mm relief/.15m corridor/≥1m feature-clearance screen. Eight fails
at its original placement111.37mm/12.385°, and after half-metre forward shift
96.72mm/12.385°. A finite preregistered six-placement map-only scan finds no
pass; no candidate is selected. Before reading controller outcomes, the domain
is revised to retain the shifted eight as explicitly rough stress outside the
moderate screen. Its slope/relief pass flags remain false; coverage/clearance
pass. Straight/arc must still pass. No failed geometry gate is relabeled as a
pass. The 686 later consistency checks concern the registered source/reference/
state boundary, not a new moderate-screen pass for eight. Comparisons isolate
method effects within each route/phase, not geometry alone across terrains.

**Criteria fixed before outcomes.** T heading RMS≤max(.8N,5°), Euler-rate RMS
≤max(.8N,.03rad/s), with relative benefits distinguished from absolute-floor
passes. Prior timed XY/lean/tilt/speed/50 ms acceleration/clip-frequency/clip-
magnitude/command-step guards remain. Add moving geometric RMS≤1.10N+1mm,
peak≤N+10mm, and require T four-condition stopping whenever N passes. All nine
pairs must pass. Geometric distance is exact distance to a fixed4097point
uniform-u polyline, not exact analytic distance. It can hide incorrect progress
at the crossing, so timed tracking remains a separate criterion.

| Route / phase | Heading RMS N→T, degrees | Moving timed XY RMS N→T, mm | Geometric RMS N→T, mm | Final goal N→T, mm |
|---|---:|---:|---:|---:|
| straight−1 |69.08→34.46|42.42→59.32|39.08→56.29|18.74→22.69|
| straight+.3 |76.25→17.89|35.81→34.67|32.57→29.23|1.26→52.38|
| straight+.9 |91.35→9.64|29.35→40.83|18.32→22.78|2.13→.54|
| arc−1 |26.07→13.98|16.91→24.87|10.91→12.60|1.96→8.67|
| arc+.3 |38.24→12.74|13.62→58.12|7.75→12.62|13.24→133.01|
| arc+.9 |83.91→18.50|24.10→25.28|13.54→21.14|7.28→40.68|
| eight−1 |96.02→76.96|46.36→28.66|39.87→15.54|32.88→42.13|
| eight+.3 |88.84→90.89|44.53→42.58|27.91→22.22|.301→28.32|
| eight+.9 |101.15→51.70|62.91→69.54|32.73→17.21|.060→12.74|

Heading/rate windows are3s through terminal, moving windows[3,35) or[3,123).
All 18 complete, finite and capped;686/686 consistency checks pass. **165/207
control checks pass;42 fail: FAIL_TANGENT_SCREEN**. Heading RMS improves 8/9,
reaches 20% benefit7/9; rateRMS improves7/9, reaches 20% benefit6/9. No absolute-floor
pass. TimedXY improves 3/9; geometric4/9. Eight−1 misses the20% heading threshold
narrowly at 19.846%reduction (.148°RMS excess), while its other22 checks pass.
Keep that failed gate; do not redefine success because it nearly passes.

**What is promising.** All three eight starts improve geometric distance, with
timed improvement2/3. This is motion evidence beyond better pointing. Straight
improves 1/3; arc 0/3, so there is no consistent general benefit under this overlay.
Eight+.9 has better geometric distance and final heading, but worse timed RMS
and final position error;
these measure different aspects and must not be combined into an invented win.

**Stopping and peaks.** N passes final 2 s four-condition settling at arc+.9,
eight+.3,eight+.9. T passes straight+.9,arc−1,eight+.9. Equal totals 3each conceal
two native successes lost and two different gains. Five-condition stopping,
which adds≤10° raw heading error throughout the same final 2 s, passes only
straight+.9 T and eight+.9 T; N none. Straight−1 T has 19.89° tilt,1.09 m/s speed,
14.12 m/s²50 ms acceleration and4.725 rad/s Euler-rate-error peaks. All actual
input caps hold. No T activity is insufficient, so the result is not a lack-of-
exposure inconclusive screen. Better average pointing is not final regulation.

**Different algebraic spike sources.** A bounded descriptive audit uses all 18
maximum normalized clipping events and±25ms contexts, declared during campaign
before outcome reads. All 144 ledger identities verify. In straight−1 N at
20.585s, rolling shaft/shell-B refs26.056/−91.896rad/s produce large joint-rate
LQR terms; motors request4.741/−.167/−7.190Nm and apply1.5/−.167/−.6. In
straight−1 T at20.975s, refs are ordinary .544/0/.183rad/s; attitude and body-
velocity feedback dominate shell-B request−7.272Nm, clipped−.6. Helper adds
only+.107Nm onA. Large rolling refs are not the source of every request; a
small direct helper term does not establish how the different closed-loop
states arose. No contact singularity or complete physical cause is proved.
Eight max normalized clipping excess N/T improves7.367/.327,3.242/3.175,
5.503/1.973; selected+.3T/+.9T events do contain dominant joint-rate blocks.

**Iteration history is part of the result.** The first dynamic attempt is
unscored: twelve processes finish, three hit a numerical reference exception,
three remaining ones are explicitly aborted with lost in-memory states disclosed.
The next accumulated clock122.99999999996062s is just below123s, but expanded
quintic cancellation yields progress1.0000000000000009. Strict geometry-domain
validation throws. A minimal clip to mathematical[0,1], preserving derivative
arithmetic and every controller parameter, fixes only that numeric domain.
Adversarial observed-clock/ULP checks pass. Stored terrain-fixture XY/V/A and
seven ground points match exactly; no new map query is performed.

All 18 corrected cases start fresh. After accidental client closure, six complete
corrected runs are recovered with their actual previously observed exit0 tool
stdout and independently verified artifact/provenance hashes; three interrupted
arc records/logs are preserved, twelve remaining jobs resume unchanged. No
first-attempt recording is pooled into corrected outcomes. Numerical replay then
finds all 12 old full recordings,3saved precision prefixes and3truth prefixes
exact by dtype/shape/arraybytes. The original partials were not in the first
120file seal; they receive explicit later bindings before replay. Earlier error
diagnosis read only time. This is correction reproducibility, not an adoption
result or new unit-test count; three unsaved aborts are excluded.

**Verification and decision.** Final scoped functions:10 reference,13 runner,
34 evaluation,9 media,7 package/restore plus one metadata-coverage regression,
with earlier stages/subtests included.
Original gains/plugins/production sources remain. All149 corrected output files
seal before canonical evaluation, which runs once. Allnine full side-by-side
videos retain actual goal holds, raw heading/rate/tilt and command metadata.
[Full I-76 record, PDF, videos and restoration](iterations/2026-11-27/tangent-heading-routes/README.md).
Keep native N selected and T experimental. The figure-eight spatial benefit
justifies a focused next hypothesis; it does not qualify the current overlay as
a general improvement or reject fully coordinated trajectory-facing control.
An archive coverage omission is also preserved: the initial suffix set omitted
JSONL recovery evidence needed by the final149-output seal. A separate metadata
amendment preserves the initial compact manifest/raw bundle, adds the exact
files with source/receipt provenance and tests missing/corrupt-JSONL behavior.
The coverage check also finds18 per-case model YAML snapshots missing from a
top-level scan; exact copies are validated against sealed prephysics provenance.
Final actual restoration must close over all149 sealed outputs and18 model
prerequisites, as well as registered result-owned tool inputs, not only the
selected inventory. Final actual-restore QA passes all167 essential
prerequisites and223 registered result-owned inputs, with all3,633 compact files
and7,746 raw members verified. No physics, video, metric or control source
changes result.

## 21. I-77: investigate the original baseline before adding complexity

The selected native N pipeline remains unchanged. I-77 first uses the nine
sealed I-76 native recordings and reconstructs three cases' rolling references
exactly over 44,603 saved states without integration. The rolling map stacks
unweighted per-contact XY constraints with scales [5,5,5,.3,.3]; those are
preferences, not hard speed limits. No bounded allocator deliberately allows
trajectory deviation in this selected baseline.

On straight −1 at 20.585 s, shaft/shell-B drive directions are 0.389° apart,
condition 571.82, and reference rates 26.06/−91.90 rad/s. Recorded pressure and
inferred support both identify shell B; equivalent points differ by 0.140 mm.
Substituting the pressure point still gives condition 383.97 and rates
17.73/−61.68 rad/s. Reference growth occurs while cross-track error is closing.
Later contact switching and the largest pulse must be distinguished from the
beginning of the response.

Three new 24 s diagnostic prefixes preserve original observer, normal, raw
allocation/cache, support feedforward, gains, preparation, fade and caps.
Native replay matches all 79 original precision fields through 24 s, except its
explicit shortened terminal held-command mask. Independent checks verify the
candidate prefixes and first-active states. A single-row hold at 20.585 s leaves
20.4–24 s geometric peak 150.7 mm versus native 148.9 mm. A ±5 rad/s feedback
reference cap during [20.400,20.650) s changes 43 rows and reduces peak to
21.98 mm and RMS from 108.24 to 16.86 mm. At 20.650 s before release acts,
error is slightly worse: 12.507 versus 11.995 mm. The benefit develops later.
This proves a selected reference-window contribution, not a general fix, motor
rating or full 45 s route success. Earlier guard/allocator regressions remain
relevant.

The late eight −1 has another pattern. Its small-position crossing near
99.175 s retains 29.7 mm/s velocity disagreement. Actual drive-rate disagreement
dominates late velocity error; body rotation partly cancels it and material
rolling residual is tiny in 98.5–100.8 s. That does not exonerate the preceding
96 s disturbance. The last jointly small position/velocity/attitude interval
ends at 96.160 s. Desired-up motion appears at 96.150 s; at 96.4 s its rate is
84.3°/s, preceding 82 mm/s velocity disagreement at 96.5 s. The rolling inverse
is well conditioned and no command clips during 96–99.2 s.

An unchanged 97.5 s native replay reproduces all 79 precision fields and captures
1,500 physical 1 ms samples over 96–97.5 s. Exported pressure-weighted solver normals change rapidly. Applying the native 100 rad/s wrench filter to actual interval
forces/moments, anchored to native filtered wrench at 96 s, matches native
intrinsic direction within 0.02345° maximum / 0.00974° RMS. The observer wrench
is not inventing those changes in this window. Equivalent contact radial
direction, surface normal, filtered normal and nearest-centre DEM tangent are
distinct observables. Their current-vs-history disagreement does not establish
wall-clock calculation delay.

Reconstructing the unchanged attitude function confirms nearly all fast target
motion comes from the normal: 152.16°/s peak versus acceleration contribution
below 0.0027°/s, with no lean cap. Baseline angular-rate reference remains zero.
The isolated attitude-reference follow-up is recorded in the
[full I-77 cause report](iterations/2026-11-27/baseline-deviation-cause/README.md).
It must compare the same untreated native target separately from its held
target; a small error to an easier target is not a balance improvement.

The final held-attitude diagnostic freezes only the raw attitude supplied to
feedback during [96.400,96.900) s, then releases it. All 79 fields before the
intervention and first-active inputs reproduce exactly; independent analysis
reconstructs all 20,601 feedback errors/LQR terms. The primary pre-release
96.900 s geometric error slightly worsens, 5.924→6.898 mm, and 97.500 s is also
slightly worse. Later geometric peak over 96.4–103 s falls 316.714→62.191 mm
and RMS 142.194→44.979 mm. Release itself introduces a 0.491 N m shaft-command
step. This confirms an early reference-response/return contribution; it does
not separate holding from release or prove that one filter or missing angular
reference is the sole cause.

Targets diverge with physical paths. At 103 s the treated robot is 7.940° from
the saved original-native attitude but only 0.020° from its current branch-local
untreated target. The former is not by itself a balance failure; the latter is
not a robustness certificate. Holding terrain attitude at a chosen event time
is a diagnostic, not an adopted controller. All five diagnostic physics runs
complete their requested shortened horizons; no full-route acceptance follows.

Keep the momentum observer and native baseline selected. Accurate force
estimation does not guarantee feasible or smooth feedback references. Neither
desired-vs-actual velocity mismatch nor one accurate contact-point sample is
sufficient to choose a new estimator. Current reports separate measured
physical contributions from unresolved mechanisms and preserve failed setups.

## 22. I-78: coherent path retiming is useful in one case, not a general fix

The student asked whether the advancing time reference truly caused departures.
I-77 shows causal reference-window effects, but it does not identify a sole
root cause. I-78 tests a remedy hypothesis without changing original LQR,
observer, lean, gains, inverse rolling map, feedforward, preparation or caps.

The original straight reference has a3s hold,32s minimum-jerk1.2m traversal,
then10s goal hold. N finishes45s. G introduces virtual time τ and rate λ∈[0,1]:
`p=g(τ)`, `v=g′(τ)λ`, `a=g″(τ)λ²+g′(τ)λdot`. It can pause without a positive
floor, but a five-second failure to advance while unfinished and away from goal
fails the experiment. G must complete plus10s actual goal hold within75s.

One private native clone evaluates full-speed command demand at current state
and virtual position, with history refreshed from the live controller. It never
integrates physics or applies commands. Rate target is the minimum of one,
inferred load-weighted planar authority/.15m/s,5rad/s over nominal largest joint
reference, and .85 over normalized nominal full native request. A two-stage
bounded cascade, .10s time constant and4s⁻¹ rate bound, smooths the clock. These
are design assumptions, not motor ratings or a certified balance reserve.
Exactly one live update commands each5ms hold. No truth contacts, camera,
heading helper, tilt shaper or future contact forecast is introduced.

Six fresh Gazebo/DART Mars straight cases at[−2.4,10]m,yaw113° and starts
−1.0/+0.3/+0.9rad use the same gains and[1.5,.6,.6Nm,.3,.3m/s]caps. All original
N precision arrays replay exactly. G reaches the reference endpoint at
35.985/35.600/35.005s and then completes10s goal holds. Primary full-path metrics:

| Shaft start | Peak path error N→G | Progress-weighted RMS N→G | Added time |
| --- | ---: | ---: | ---: |
| −1.0 | 148.9→102.0 mm | 50.0→34.0 mm | .985s |
| +0.3 | 124.6→124.4 mm | 42.9→39.7 mm | .600s |
| +0.9 | 59.7→59.2 mm | 21.3→21.2 mm | .005s |

All180 setup checks pass;80/82 performance checks pass. At+0.3 absolute tilt
9.397→9.970° exceeds the native+.5° margin, and speed.1819→.2284m/s exceeds
.2101m/s. No phase/gate/parameter retuning follows results. All six meet final
position/speed convergence; only G−1 meets full position/speed/rotation/attitude
settling. G−1 clipping time drops.680→.240s but largest joint reference is still
66.13rad/s versus91.90 native. This is not an enforced future-input constraint.

At+0.3, G's peak speed occurs19.730s while desired speed is only.03869m/s and
no same-row command clips. Tilt peaks20.070s during reacceleration, when desired
acceleration is.07785m/s² and a motor request−.6594Nm clips to−.6Nm. Changed
reference/contact/state histories are associations, not isolated physical causes.
Slowing desired motion can alter balancing motion and does not directly cap
actual motion. The governor has no prediction or invariance proof.

Two independent raw-data audits reproduce scalar metrics and all82 decisions;
one covers564 scalar leaves. Original registered analysis is preserved alongside
pre-array structural/arrival corrections, without numerical gate changes. A
later prose claim that G+.9 never retimed was wrong; saved reports were correct:
first changed reference19.815s, minimum rate.9862, actual lag4.631ms. Direct raw
checks confirm the canonical metrics. No physics rerun corrects the prose.

Keep N selected. One meaningful improvement, two nearly unchanged peaks and a
regression support continued diagnosis, not claims that the clock alone caused
the problem or more threshold tuning must cure it. Sources, plots, PDF, videos,
conditions and reproduction are indexed in the
[I-78 report](iterations/2026-11-28/path-progress-governor/README.md).

## 23. I-79: sudden terrain may invalidate preview, but false contact is unverified

The student suggests an unseen sudden slope invalidates current-motion contact
preview. This is plausible: native synchronization extrapolates constant body/
joint velocity for 120 ms against a frozen observer-derived plane. It cannot
know arbitrary unseen terrain. A different future slope can change the incoming
surface, onset time and speed needed for preparation.

However, this preview only blends incoming-drive preparation. It does not
declare current support. Momentum observation and the geometry-based locator
infer support separately. Completed-interval averaging and filtering have
temporal effects; lockstep simulation does not establish computation delay.

Existing I-77 eight evidence shows real rapid normal changes, close agreement
between observer and same-filter physical interval-wrench direction (maximum
.02345°), and a subsequently filtered controller normal that can differ from
current pressure normal by6.076°. At96.4s the latter gap is5.025°, desired-up
rate84.315°/s versus actual~.46°/s; selected rows still carry shellB pressure.
Thus accurate wrench observation plus filtering and a demanding lean target
remains possible without a false support identity. Changing solver normals alone
does not prove a particular sudden terrain facet: actual contact locations and
facet identities are needed. Straight20.585s also retains weak rolling geometry
when the nearly correct estimated point is replaced with pressure geometry.

Existing I-76/I-78 precision does not save the full original preview targets
(selected horizons, margins/gaps and target speeds). Therefore the chain
terrain change→wrong preview→departure is not established. I-79 only reviews
source and copies qualified prior values; no physics, tuning or control change.
A short unchanged instrumented replay is proposed to compare each past preview
with later actual contacts, alongside observer/normal/lean histories. Only if
wrong preparation precedes departure should an isolated preparation intervention
test causality. This does not restart camera/particle-filter development.
[I-79 source bindings, evidence and proposed test](iterations/2026-11-28/terrain-contact-hypothesis/README.md).

## 24. I-80: the user identifies downhill motion in the video

The user points to I-76 eight −1 native/left panel at 101.500 s, suggesting the
robot simply rolls off the slope rather than visibly executing a wrong motion.
Reviewing the exact video and original logs confirms a real downhill descent.
At that frame the actual pressure-location terrain facet slopes 8.644°, measured
vertical speed is −.073419066 m/s and terrain gradient dotted with actual XY
velocity is −.073419647 m/s. XY velocity is 16.313° from downhill. The wheel
centre/underlying DEM fall 33.919/32.495 mm over 100–102.5 s. All 801 saved
99–103 s rows retain positive wheel pressure, minimum 10.282 N. This supports
motion following terrain rather than a demonstrated sustained free fall;
unloading between the 5 ms samples is not ruled out.

Useful characterization: loss of path tracking during supported downhill motion,
accompanied by rapid rotation and saturated correction. At 101.5 s actual XY
speed is .5032 m/s, desired ~.0219 m/s, world-z rotation −199.9°/s and timed
error 201.677 mm. That observed motion alone proves neither false contact nor
a wrong command.
Nor is gravity proved to account for all excess motion: work/force contributions
are not separated. A larger actual pressure-facet grade change 8.644→4.813° occurs
at 101.550 s, after substantial acceleration. The 100.835 s first clipped-command
marker has no simultaneous pressure-facet change and is not an exact instability
onset.

There is also a hidden routing event. At 101.495/.500 s pressure is on shell A
while inferred support is belt A, with belt requests −1.966/−1.923 m/s clipped
to −.3. At 101.505/.510 s inference switches to shell A and motor requests
−5.020/−4.516 N m clip to −.6. At 101.515 s inference returns to belt A while
sampled pressure stays on shell A. Gain rows change too. At 101.5 s point
disagreement is only .496 mm. These comparisons are last 1 ms pressure saved
every 5 ms versus filtered completed-interval inference, not a clean observer
error count or causal proof. The current command acts after the state.

I-80 runs no new physics and changes no controller. It preserves exact decoded
frames, collision-mesh queries, motion/pressure/command plots, sources and failed
analysis setup. Keep native N. The proposed next diagnostic is an unchanged
replay with fine actual-contact/interval-wrench/preview records around
100.75–101.65 s, followed by a separate causal intervention only if warranted.
No such replay is run here.
[I-80 evidence and presentation wording](iterations/2026-11-28/slope-edge-review/README.md).

## 25. I-81: new physical trace identifies loaded-belt downhill traction

The user prefers the current LQR, observer and feedforward, and asks whether an
unseen slope simply exceeds holding torque. I-81 runs one original I-76 eight −1
native Gazebo/DART prefix from reset to 102 s, capturing actual 1 ms contacts
over 100.5–101.8 s and 261 full 5 ms preview/controller snapshots. The 181 focus
anchors cover 724 original selected-horizon targets. All 79 precision arrays
match 20,401 original rows exactly, except the shortened final unheld-command
flag. No controller or physical parameter changes.

At completed 100.900 s, ground contact contributes **+10.598 N downhill** and
gravity **+3.234 N**, sampled sum **+13.833 N**, matching whole-COM momentum
projection +13.828 N. The command was issued at 100.895 s: belt A actually
carries load, inference selects belt A, requested speed −.889 m/s clips to
−.300 m/s and preparation adds zero. Belt LQR contributions are roll/pitch
−.452, body linear velocity −.198, body angular velocity −.164 and XY position
−.078 m/s. These are algebraic components, not independent causal effects. At
101.000 s ground adds +7.330 N, comprising belt A +9.686 N and shell A −2.356 N;
the prior belt request −.918 clips to −.300, again with no preparation delta.

Other intervals brake. Contact/gravity integrals along the changing downhill
direction over 1.3 s are −3.180/+3.635 N s; they are not fixed-world momentum
components. Ground can reinforce gravity in pulses without doing so throughout.
This rejects a gravity-only description of those pulses, not a full motor/
passive/contact work decomposition. A balancing controller can move the base
to correct attitude; a large roll/pitch command does not establish a gain bug.
Belts have prescribed speed actuation, so speed clipping neither identifies a
finite belt-motor torque capacity nor proves the slope cannot be held statically.

Whole-COM external-force balance has RMS .01971 N, maximum .17146 N, against
18.2466 N model weight across 260 intervals. Observer interval-force discrepancy
has RMS .02010 N; same-filter physical-vs-observer direction RMS .08265°,
maximum .40917°. The physical filter is seeded at 100.5 s; no delay is fitted.
At 100.900 s controller-normal versus interval-pressure direction differs only
.0106°, while own-up error is 4.337°. A later 6.406° normal gap and 184.945°/s
desired-up rate cannot be assigned as the earlier pulse's cause merely because
they are large.

Within 181 interval-END focus rows, dominant families differ at 52 rows versus
the last physical sample and 56 versus prior-5-ms means. Sixteen last-sample
differences agree with the interval, and nine inferred families have no pressure
in any of those five samples. These are different filtered/timed quantities,
not a clean observer-error count. For 100 prepared targets, constant-velocity
versus actual-future-pose margins on the same frozen plane differ .175 mm RMS,
.533 mm maximum absolute. Exposure is not force onset; 43 future-loaded targets
must not be presented as 43% accuracy.

A separately registered posthoc supplement uses 181 command-START focus holds:
148 nonzero belt-A commands include 38 with no contact, 67 partial and 43 with
pressure in all five samples; 103 clipped holds include seven with no contact.
This denominator is shifted from interval-END rows and labeled. An unloaded
shell motor is not called ineffective because its reaction affects balance.
Independent MuJoCo kinematics (no dynamics integration) confirm analytic COM
and all 724 preview margins/gaps/residuals; 26,264 scalar leaves agree.

Keep native N. The next proposed causal diagnostic isolates loaded-belt LQR
feedback in a bounded same-prefix window, preserving observer/feedforward/
preparation and measuring balance, tracking and release. No such intervention
or accepted cure is run here. Exact sources, failed compile/test setup stages,
raw records and independent proofs are retained in a 93.9 MB local bundle plus
compact repository evidence. [I-81 report/PDF/reproduction](iterations/2026-11-28/slope-response-trace/README.md).

## 26. I-82: higher operating belt capacity improves the current figure-eight

The user asks to revisit the 0.30 m/s belt limit and see the comparison video.
I-82 completes two fresh **133 s Gazebo/DART** runs of the original I-76 native
eight −1 rad rough-stress case: **B030** at 0.30 m/s and **B060** at 0.60 m/s
on both belts. Each run includes the initial three-second hold, 120-second
timed motion and full ten-second goal hold. Control remains 5 ms and physics
1 ms. This is a capacity comparison with the original LQR/observer/feedforward
architecture, not a new estimator or a heading-control overlay.

The original configuration, gain cache/design, torque bounds, reference and
initial state remain fixed. Only operating belt bounds change after ordinary
gain construction, in both the physical plant and measured-state mirror.
Native incoming preparation also clips against that operating bound. It can
therefore change future unclipped requests through history and preparation;
this is not a final-clipping-only ablation or a redesigned LQR.

| Recorded metric | B030 reference | B060 variant |
| --- | ---: | ---: |
| Moving timed XY RMS, [3,123) s | 46.359 mm | 23.362 mm |
| Full timed XY peak, [0,133] s | 336.408 mm | 72.167 mm |
| Moving geometric path RMS | 39.871 mm | 15.205 mm |
| Final goal error at 133 s | 32.880 mm | 0.877 mm |
| Peak own-reference up error | 9.461° | 2.880° |
| Peak absolute platform tilt | 12.230° | 11.871° |
| Peak planar speed | 0.6723 m/s | 0.2573 m/s |
| Strict final four-condition settling | Fail | Fail |

Both complete; completion is distinct from acceptance. All **111 setup checks
and 30 fixed performance checks pass**, giving **PASS_CAPACITY_SCREEN** for
this pair. The frozen screen requires at least 10% moving timed-RMS reduction,
20% full timed-peak reduction, and margins on geometric tracking, final error,
balance, speed, acceleration, rotation, common-scale command steps and joint
torque clipping. Own-cap and original-0.30-cap command statistics are both
reported, so increasing a normalization denominator is not counted as the
improvement. Terminal commands with no subsequent physical hold are excluded.
The full path is scored, not only the favorable slope window.

Fresh B030 exactly reproduces **all 79 original precision arrays across 26,601
rows**, including the full goal hold. Independent raw reconstruction, without
importing the canonical metric functions, matches **124 scalars and all 30
gate values/decisions**; maximum scalar difference is 1.74×10⁻¹². These overlap
the primary checks and are not additive tests or a full repository test suite.
Pure scoring contracts and saved-old-record parity checks are separately
preserved. An absolute-versus-signed angular-speed correction was established
from old evidence before new scoring case-array reads; earlier source/error stages
remain archived rather than replaced.

**Why can a passing variant still fail settling?** The registered gate preserves
four-condition settling if B030 succeeds; it does not require B060 to create a
success when B030 fails. Both absolute results are therefore explicit. During
the final [131,133] s, B060 maximum goal distance is 0.970 mm, XY speed 0.290 mm/s
and own-up error 0.00423°, passing the 20 mm, 20 mm/s and 2° limits. Its maximum
world-z angular speed is 0.106371 rad/s (**6.095°/s**), above 0.05 rad/s, so
strict settling fails. B030 fails position (32.880 mm maximum) and rotation
(0.350080 rad/s); speed and attitude pass. B060 has excellent translational
return here, not a complete stationary stop. Free heading does not eliminate
the need to report residual rotation.

**What does this establish about the slope episode?** The first applied-command
difference is at **80.880 s**, well before the 100.5–103 s diagnostic window.
Both runs retain 1 ms contact traces over 100.5–101.8 s: 1,300 substeps and 260
completed holds each. At completed 100.900 s, contact-plus-gravity downhill force
is +13.833 N for B030 versus −0.012 N for B060. Their states and contact histories
already differ, so this is a comparison of whole capacity histories at the same
clock. It does not isolate a same-state correction to the original force pulse,
prove every observer estimate correct, or complete a motor/passive-work
decomposition. The earlier proposed same-prefix loaded-feedback intervention
has not been performed by this capacity experiment.

**Decision:** 0.60 m/s is the **leading experimental capacity variant** after a
clear positive result in this current case. Keep 0.30 as the reference baseline;
do not silently promote defaults or claim robustness across starts and routes.
The original architecture, gains and configuration are retained. Prescribed
surface-speed belts do not demonstrate a finite motor torque-speed envelope,
so these are assumed simulation operating bounds, not hardware validation.

Earlier [I-49](iterations/2026-11-26/belt-capacity-sweep/README.md) remains valid:
it compared 0.30/0.60/0.90 m/s on a **different 44 s figure-eight, +0.9 rad start
and yaw 45°** and found mixed tracking/turn/settling tradeoffs. I-82 does not
overwrite those results; current-case benefit and generalization are separate.

[I-82 report, PDF, plots and reproduction](iterations/2026-11-28/current-belt-capacity/README.md)
· [Full comparison video](../results/current_belt_capacity_20261128/publication/video_stage01/eight_m100_B030_B060.mp4)
· [98–104 s event video](../results/current_belt_capacity_20261128/publication/video_stage01/event_98_104_B030_B060.mp4).
The large videos and rollouts are local ignored artifacts; a plain clone needs
the report's identified shareable bundle to obtain them.

## 27. I-83: first return, sustained recovery and persistence are different

The user accepts terrain disturbance but wants quick recovery, and proposes
combining remembered depth terrain with the observer and preview. I-83 first
assesses the **existing I-82 B030/B060 recordings**; no physics/controller runs
or I-82 acceptance-gate changes occur. Earlier I-44/I-45 camera-memory tests
were offline and never commanded the live LQR, so their videos were not
closed-loop map-control comparisons.

Definitions are fixed before these new reductions, with I-82 outcomes already
known; this is not blind preregistration. The common anchor is 100.5 s, focus
ends at 104 s, and follow-through ends at 133 s. All five criteria are already
outside at the anchor: **onset is left-censored**. Report elapsed return from
that clock, not latency from an identified physical disturbance onset.

The intended final path quarter, u∈[0.75,1], is declared before projection,
using 1,025 vertices from the original 4,097-point eight. This avoids a false
rejoin on another branch at the crossing. Spatial nominal velocity is evaluated
at fractional projected progress by inverting the original quintic clock;
it retains the speed profile in space without a timed-position deadline.
Global nearest-path and clocked tracking metrics remain separately reported.

Primary **path_motion** requires distance ≤20 mm, full XY spatial-velocity
residual ≤20 mm/s, own-reference up error ≤2°, and absolute tilt ≤15°. The
15° guard is a declared engineering preference, not a stability guarantee.
Two continuous seconds require 401 states at 200 Hz; one-second sensitivity
requires 201. A qualifying later exit needs 21 bad states spanning 100 ms.
The strict **path_full** adds |world-z rotation|≤0.05 rad/s. The two timed
criteria use clocked position/velocity instead; geometric-only is also kept.

| Path-motion entry, elapsed from 100.5 s | B030, 0.30 m/s | B060, 0.60 m/s |
| --- | ---: | ---: |
| First threshold entry | 9.460 s | 3.380 s |
| Entry sustained for 1 s | 16.455 s | 3.380 s |
| Primary entry sustained for 2 s | 16.455 s | 17.175 s |

B060's initial good interval is only **1.705 s**, ending at 105.585 s; its
velocity residual leaves the band at 105.590–106.000 s. Attitude and the 15°
guard remain acceptable. Thus first/one-second return improves markedly, but
the primary two-second entry is **0.720 s later**. Its eventual continuous
path-motion tail is **117.675–133 s**. B030's earlier two-second recovery has
two later qualifying exits, starting at **126.555 s**, and ends outside.
Neither ever enters the strict simultaneous spin-inclusive criteria; those
returns are right-censored. Later exits can include new terrain disturbances,
so they are not automatically overshoot from the original event.

Independent reconstruction matches **60 signal arrays, 10 predicate arrays
and 1,317 numeric ledger leaves**, plus every nested status, censoring flag,
exit/count and tail field. Fifteen selected pure scoring contracts pass;
draft failures/corrections remain recorded. These scopes overlap and are not
an additive full repository test count. No new physical trial is implied.

**Decision:** keep I-82's positive capacity screen and 0.60 leading variant;
I-83 adds the objective of fast **and durable** recovery rather than replacing
that result. The subsequent I-84 runtime/shadow audit stops its preparation-only
candidate before a live comparison. Future mapped geometry remains distinct
from observer-estimated
current support and unknown regions; map accuracy alone cannot demonstrate
better recovery.

[I-83 report, PDF, plots and reproduction](iterations/2026-11-28/recovery-assessment/README.md)
· [Annotated recovery video](../results/recovery_assessment_20261128/publication/video_stage01/recovery_100p5_133_B030_B060.mp4).

## 28. I-84: mapped support is available, but preparation is inactive here

The user approves recovery assessment followed by one terrain-informed
comparison. I-84 implements an opt-in runtime/shadow audit before deciding
whether its particular command interface has a useful intervention in the
selected episode. It reuses the existing I-82 B060 history, not new physics.
The live architecture remains native LQR, momentum observer, support locator,
rolling/holding feedforward and incoming-drive preparation.

Four causal depth views accumulate a static 2.5D terrain memory using exact
capture-time simulated pose. There are **2,661 batches / 10,644 frames**;
2,660 batches are delivered and one remains pending at recording end.
Ideal finite-view depth, exact pose, 50 ms delivery latency and constant-velocity
future configuration are assumptions, not hardware, SLAM or force prediction.
Unknown/rejected regions retain explicit fallback. No MPC or new contact
estimator is introduced, and the audit does not update the observer.

The audit covers **1,158 unique anchors**: 267 uniform and 901 dense, with ten
overlapping. Canonical native-parity and current-value guard errors are exactly
zero. Independent saved-record verification passes, including calibration,
capture poses, delivery, fallback and shadow-command reconstruction; floating
reconstruction residuals there are negligible rather than literally all zero.

The registered focus is **100.5–101.8 s**, 261 anchors, inside the dense
**99.5–104 s** window of 901 anchors. Both sets have complete accepted mapped
future support: **261/261 and 901/901**. However, native and mapped preparation
weights are both zero at every dense anchor. Shadow applied-command change is
therefore zero, and there are **zero registered focus opportunities** against
the minimum ten. The valid outcome is
**STOP_NO_REGISTERED_FOCUS_UTILITY_NO_LIVE_TRIAL**.

The candidate can change only unloaded-drive preparation. That channel was
inactive while the selected episode unfolded, so better future terrain could
not change its command. This is **not a visibility failure**, a demonstrated
camera-induced regression, or proof that terrain knowledge has no control
value. No zero-action live trial is run, and shadow commands are not motion
results. Uniform anchors elsewhere include 94 with accepted nonzero mapped
preparation and 50 registered potential opportunities; those were not selected after seeing
the result to replace the declared focus or launch a different live trial.

**Decision:** retain the current LQR/observer/feedforward architecture and
I-82's promising 0.60 operating-cap variant, with I-83's fast-versus-durable
recovery qualifications intact. Using mapped geometry to anticipate **loaded
velocity or lean references**, while the observer checks current loaded support,
was a **new proposal at I-84 completion**. It was not implemented, evaluated or
accepted by that preparation-only audit; the following I-85 tests one lean
candidate and rejects it. Exact source snapshots, development stages and stopping
evidence remain part of the iteration history; do not turn this STOP into a
claim of driving improvement or a general rejection of mapped terrain.

[I-84 report, evidence and reproduction](iterations/2026-11-28/terrain-recovery-preview/README.md).

## 29. I-85: one terrain-lean trial fails the sustained-recovery objective

The user authorizes one attempt, with the explicit instruction to abandon this
terrain-assisted direction if it is not useful and return to baseline recovery.
Two fresh **133 s Gazebo/DART** native eight −1 rad runs compare N with one
terrain-informed lean candidate T. Both retain 0.60 m/s operating belt caps,
the original 0.30-based configuration/gain design, momentum observer, current
support inference, holding feedforward, rolling references and preparation.
Fresh N reproduces **all 79 I-82 B060 arrays exactly** over 26,601 rows.

T queries the delivered four-view terrain memory at the current inferred foot
and 0.50 s ahead under measured constant XY velocity. Future-minus-current
mapped-normal lean contrast supplies at most **2° extra tilt**. Only the added
correction is filtered, with a 0.10 s time constant and smooth ramps over
99.5–100.5 and 103–104 s. Its angular-reference contribution is bounded by
**0.15 rad/s**, including the ramps; native references are returned exactly
outside 99.5–104 s. The current observer normal is not replaced in holding,
rolling or gain routing. The added rate differentiates only that correction;
native changing-lean and carried-yaw zero-rate conventions remain.

Primary balance/recovery is graded against the **unmodified native attitude
rule at each arm's own current state**, not T's moved target. Shaped-target
tracking and same-clock N attitude are separate diagnostics. The fixed screen
requires at least one-second earlier two-second path-motion entry, uninterrupted
acceptable motion afterward through 133 s, meaningful command action and
tracking/balance/motion/clipping nonregression.

| Metric | N | Terrain lean T |
| --- | ---: | ---: |
| Primary two-second entry | 117.675 s | 118.325 s |
| Moving timed XY RMS | 23.362 mm | 21.809 mm |
| Full timed XY peak | 72.167 mm | 65.163 mm |
| Focus spatial-velocity peak | 33.177 mm/s | 23.498 mm/s |
| Focus intended-path peak | 37.526 mm | 38.799 mm |
| Final goal error | 0.877 mm | 0.986 mm |

Both stay good through 133 s after their primary entries. Clipping is zero;
full tilt, planar-speed and spin peaks are unchanged. The result is
**STOP_CANDIDATE: 36/37 checks pass**. Only the primary entry gate fails:
T is 0.650 s later, rather than entry by 116.675 s. The modest error benefits
are retained, but do not establish the requested faster durable recovery.

A source-only review found the original evaluator checked a good final tail
rather than continuity from the first sustained entry. A separately preserved
analysis correction, after N completed and before T output reads, enforces the
intended uninterrupted condition. All 117 original frozen sources remain
unchanged, and legacy/corrected decisions both STOP. Independent saved-record
verification agrees on 60 signal arrays, ten predicate arrays, 1,568 numerical
recovery/metric leaves and the gates. These are verification scopes, not an
additive full-repository test count; both simulations completing is separate
from acceptance.

A separately registered posthoc diagnostic uses the **old I-82 B060** window
105.4–106.1 s, not new I-85 trajectories. A short contact/load sample change
near 105.525–105.530 s precedes the velocity-band failure at 105.590 s. The
velocity residual reaches 107.139 mm/s while intended-path distance stays below
8.24 mm and native own-up error below 1.26°. All commands are unsaturated;
belts, preparation increments and rolling feedforward are zero, and joint
references stay small. The changing current normal and native lean/holding
response warrant investigation. Last-completed-1-ms solver samples are not
interval forces or proof of a complete airborne interval; full causality remains
unproven without an appropriately isolated diagnostic.

**Decision:** park terrain assistance for this task, with no tuning, retry,
new map module or estimator replacement. Keep native N and the promising 0.60
capacity setting. Focus next on baseline velocity recovery and its response to
current contact/normal-derived references. This follows the user's stopping
instruction and preserves the partial benefits and unsuccessful iteration.

[I-85 report, PDF, source history and reproduction](iterations/2026-11-28/terrain-lean-trial/README.md)
· [99.5–133 s comparison video](../results/terrain_lean_trial_20261128/publication/video_stage01/native_vs_terrain_lean_99p5_133.mp4).

## 30. I-86: baseline recovery force trace and deferred multi-contact work

The user returns to native motion recovery after the small I-85 difference.
One new Gazebo/DART prefix, original rough-stress Mars eight at -1 rad/yaw158°,
retains original LQR gains, observer, current contact inference, feedforward,
preparation and B060 0.60 m/s operating limits. It stops at106.5 s and exactly
reproduces all79 original B060 fields over21,301 rows. The final command-held
flag is explicitly shortened. This is a diagnostic, not a full-route fix test.

Capture105.0–106.3 s at1 ms under unchanged5 ms feedback. Across all260 holds,
contact-plus-gravity versus whole-COM momentum rate closes to0.000276 N RMS,
maximum0.001011 N. Analytic and independent MuJoCo recorded-state kinematics
agree; MuJoCo performs no physics integration. All positive pressure belongs
to shell A, with maximum loaded-point separation1.2245 mm. No second loaded
family/group appears under fixed descriptive share sensitivities. Multiple
solver points in this small manifold do not prove multiple independent supports.

The 1 ms solves ending105.525 and105.724 have zero resolved contacts/ground
force. These isolated samples do not establish5 ms airborne intervals or a
unique geometric cause. At the first, gravity explains vertical COM acceleration.
The later107.139 mm/s wheel-centre velocity residual peaks105.745 s. From
105.530 to peak, signed X changes satisfy -106.982 = -38.555 -68.428 mm/s for
wheel centre = whole COM + relative motion. This is a kinematic identity, not
an independent partition of controller/terrain causes.

The native lean target changes roughly9.3→5.6°. At peak, desired up changes
24.692 degrees/s, actual up30.912, supplied angular-rate reference0. All focus
commands remain unsaturated, path error≤8.237 mm and native up error≤1.2583°;
belts/preparation/rolling feedforward are0. Interval observer-force discrepancy
is0.000296 N RMS; same-filter intrinsic-normal discrepancy0.00636° RMS. The
controller's later normal filter and raw interval pressure are different
observables and may differ4.499° without proving a bad momentum estimate.

**Decision:** retain baseline and defer multi-contact expansion for this event.
Investigate balance-reference/holding/feedback response rather than replacing
the observer. One proposed causal test retains the native target-angle rule,
holding, routing and gains and changes only the desired-up angular-rate
reference. I-43 also shaped the angle and had mixed results; those negative
results remain relevant. No rate-only intervention, recovery improvement,
production change or automatic default promotion is claimed by I-86.

[I-86 report, PDF, video and reproduction](iterations/2026-11-28/baseline-recovery-trace/README.md).

## 31. I-87: rate-only feedback buys earlier return with a sharper transient

I-86 motivates a matched physical test of the zero angular-rate convention.
Use the causal minimal rotation from consecutive native desired-up vectors
over5 ms, map to the actual body frame, cap at60 degrees/s and ramp it only
over105.4–106.3 s. Native desired-angle rule, current normal, holding, gain/
drive routing, observer and rolling/preparation algorithms remain unchanged.
Only angular feedback-reference slots change; restore the native cached
dropout velocity reference to prevent a leak into rolling/preparation.
No carried actual-yaw derivative or spin about desired up is added.

One fresh133 s native-versus-rate pair uses the original rough-stress Mars
eight, shaftstart-1 rad/yaw158 degrees and0.60 m/s operating belt caps after
original0.30-based gain construction. Fresh N reproduces all79 B060 arrays;
R preserves all79 prefix fields through105.4 s and state/observer through
first exact changed command105.405 s. The preselected window starts before
the known unloading: later physical disturbances can differ too.

| Measure | N | R |
| --- | ---: | ---: |
| First2 s path-motion recovery entry | 117.675 s | 116.415 s |
| Remains good afterward through133 s | Yes | Yes |
| Local velocity residual peak | 107.139 mm/s | 278.145 mm/s |
| Local velocity residual RMS | 48.161 mm/s | 75.253 mm/s |
| Full50 ms wheel-centre acceleration peak | 4.640 m/s² | 5.987 m/s² |
| Moving timed XY RMS | 23.362 mm | 23.063 mm |
| Full timed XY peak | 72.167 mm | 69.021 mm |

The primary1 s earlier-entry gate passes, as does persistence, but four of74
checks fail: full acceleration, focus velocity, full XY speed and final-quarter
acceleration. All integrity/reference-isolation checks pass, and actual input
clipping is zero. Both physical runs complete133 s. Decision **STOP_CANDIDATE**;
keep the earlier durable return and improved release/position metrics visible
alongside the much sharper transient. No tuning/retry or default change.

A separately prospective131–133 s addendum finds both pass position, speed and
native-up bands but fail strict spin. Residual world-Z spin rises6.095→6.591
degrees/s. Primary path-motion recovery must not be called full settling.
Independent verification matches64 signal arrays/ten predicate arrays/1,610
numerical leaves and all gates, plus20arrays/58leaves for the terminal report.
These scopes overlap and are not extra physical trials.

Rate reference peaks60 degrees/s and briefly reaches its raw cap. Same-state
pre-sync K_omega*omega components can exceed individual input caps while
canceling other terms; summed actual commands remain unsaturated. This is
not an actuator violation or a unique physical causal partition. The result
establishes that rate treatment changes the closed-loop tradeoff, not that
native zero-rate was a bug or the sole original cause. An observer-derived
target is endogenous; differentiating it can amplify a coupled response.
Balance-motion damping and feasibility remain the research target, with
multi-contact expansion still deferred for the I-86 event. I-43 changed the
target angle as well as its rate and had mixed results; it remains relevant.

[I-87 result, PDF, videos and reproduction](iterations/2026-11-28/native-rate-ablation/README.md).

## 32. I-88: a gentler rate reference, with immediate recovery still unresolved

I-88 changes the rate-conditioning method, not native desired angles. Retain
I-87's causal desired-up derivative,60 degrees/s raw cap and105.4–106.3 s
quintic weighted target. Choose each final WORLD rate as the nearest feasible
point in two balls: one about the preceding applied world rate with radius
150 degrees/s² times5 ms, and one about zero with radius min(60 degrees/s,
150 degrees/s² times remaining nominal time to106.3 s). The latter ensures
the intervention can reach exactly zero without violating the release bound.
This analytic projection limits sampled reference changes, not actual robot/
motor acceleration or continuous-time signal derivatives. Body-coordinate
slew can be larger as the body rotates. The carried state can have a small
component about current desired up; no exact-zero-spin assertion is made.

Two fresh full133 s native N/slew-limited S runs use the same B060 eight,
shaftstart-1 rad/yaw158 degrees,0.60 operating belt caps after original0.30
gain construction. Fresh N matches all79 original arrays; S's prefix through
105.4 s and state/observer through firstchangedcommand105.405 s match exactly.
Only angular feedback slots change; native dropout-held references are restored.
Historical I-87 R appears as a labelled dashed reference, not a third new run
or a retroactively regraded result.

| Measure | N | Historical R | S |
| --- | ---: | ---: | ---: |
| Full remaining-run first2 s durable entry | 117.675 s | 116.415 s | 115.685 s |
| Immediate first continuous1 s recovery | 106.005 s | 105.865 s | 105.995 s |
| Local velocity residual peak | 107 mm/s | 278 mm/s | 150 mm/s |
| Local50 ms wheel-centre acceleration peak | 0.806 m/s² | 5.987 m/s² | 1.980 m/s² |
| Terminal spin maximum | 6.095 degrees/s | 6.591 degrees/s | 6.569 degrees/s |

S's early threshold return105.765 s is followed by reexit105.810–105.960 s.
Its continuous1 s local gain is only0.010 s. The larger1.990 s primary gain
includes later terrain/history changes and cannot be interpreted as isolated
disturbance-response latency. Both remain good after their eventual primary
entries. S improves timedRMS23.362→23.000 mm andpeak72.167→68.221 mm, but
fails focusvelocity150.457 versus allowed127.853 mm/s and terminalspin.114645
versus allowed.111689 rad/s. **STOP_CANDIDATE,77/79 checks pass.** Both pass
goal position/speed/native-up settling and fail strict spin. The new terminal
nonregression gate is prospective for I-88 and does not change I-87's decision.

S reference peak24.124 degrees/s, maximum sampled WORLD slew150 degrees/s²,
endpoint/outside exactly zero. Residual current-up component.001247 rad/s;
body-coordinate slew151.37 degrees/s² is not the constrained quantity. Actual
shaft command-step peak decreases, but shell command steps increase. Bounding
a reference does not bound every motor-command step or physical acceleration.
Actual input clipping remains zero. No total-torque optimization or new LQR
gain design is introduced by the two-ball reference projection.

Independent reconstruction matches64 signal arrays/ten predicates/1,562
numerical leaves and all79 decisions. A source-only pre-data audit found the
initial KKT verifier needed a geometric qualification at external ball tangency;
the original source is preserved and stage02 adds a singleton/tiny-lens proof.
Ten final independent contracts include the earlier nine. Policy, physics and
canonical gates never changed for this correction. These are verification
scopes, not extra physical trials or a full repository suite.

**Decision:** keep the original baseline. The method blunts the previous
candidate's abruptness but does not establish an accepted immediate recovery
improvement. Retain partial late-benchmark/position benefits and both failed
gates; do not silently promote77/79 or assume a further parameter sweep is
validated. One local clock-gated setting does not establish a general terrain
event detector, cross-phase robustness, contact-estimator deficiency or a
controller cure. No production/default change or outcome-driven retry.

[I-88 report, PDF, videos and reproduction](iterations/2026-11-28/slew-limited-rate/README.md).

## 33. Sources, attribution, and how to continue a discussion

The repository's [study-guide PDF](iterations/2026-11-26/presentation-preparation/control-and-observer-study-guide.pdf)
and [teammate handoff](TEAMMATE_HANDOFF.md) provide further derivations and
evidence links. Primary references already checked in that guide are:

- Russ Tedrake, [*Underactuated Robotics*: Linear Quadratic Regulators](https://underactuated.mit.edu/lqr.html).
- A. De Luca and R. Mattone, [“Sensorless Robot Collision Detection and Hybrid Force/Motion Control,” ICRA 2005](https://www.diag.uniroma1.it/~labrob/pub/papers/ICRA05_CollDetect.pdf), DOI `10.1109/ROBOT.2005.1570247`.
- A. De Luca and R. Mattone, [“Actuator failure detection and isolation using generalized momenta,” ICRA 2003](https://doi.org/10.1109/ROBOT.2003.1241665).
- [MuJoCo computation documentation](https://mujoco.readthedocs.io/en/stable/computation/index.html) and [SciPy's discrete Riccati solver](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.linalg.solve_discrete_are.html).
- [Gazebo Harmonic documentation](https://gazebosim.org/docs/harmonic/comparison/) and [Leo Rover simulator/Mars assets](https://github.com/LeoRover/leo_simulator-ros2).

The momentum implementation is a project adaptation, not a claim of exact
equivalence to a cited paper. Project-specific controller/diagnostic code,
experiment orchestration, analysis, and drafting used **Codex/AI assistance**.
Students should identify actual individual contributions from their own work
records, understand the implementation, and cite third-party ideas/tools.
This document cannot assign personal authorship.

For further questions, start from the live pipeline in Sections 2–6. For a
numerical claim, identify the recording, clock, evaluation mask, policy, and
comparison denominator. If code or logs are missing, request them. Label a
suggested fix as a proposal until implemented and tested; do not silently
promote offline family-label improvements into better balance or tracking.


## 33. I-89: holding-feedforward changes are a modest local contribution

Question: does the changing nonzero support-torque branch explain the later
velocity excursion? Earlier rate-only and slew-limited reference candidates
remain rejected. This experiment holds neither the desired angle nor the LQR
output; prior attitude freezes do not answer this different question.

N and H are fresh Gazebo/DART replays of the original eight, shaft phase−1 rad,
yaw 158°, rough-stress Mars case through 106.5 s. The reference remains133 s,
but these are shortened diagnostics. Gains/configuration retain 0.30 m/s design
bounds; operating/mirror belts use I-82 B060's0.60 m/s caps. Exact simulated body
state is allowed; physical contact/terrain truth remains evaluation-only.

H captures the actual support contribution at 105.535 s:
[0.347405,0.094290,0,0,0] in the five command units. It holds that vector over
[105.535,105.635) s at native support multiplier 1.0, with native normal, angle,
gains/LQR, observer, rolling references and preparation live. The held term is
PRE-sync/fade/clipping; it is not an independently fixed physical motor term.
Entry has no step. First applied difference105.540 s has identical prior state,
observer and raw contact history; initial unload/reload is preserved. N matches
all 79 original B060 fields/21,301 rows apart from the explicit final unheld
flag; native raw1 ms arrays match I-86 excluding caller metadata. Both final
states are 106.5 s, without physical failure.

Primary endpoint is the state at 105.635 s before release acts:

| Measure | N | H |
| --- | ---: | ---: |
| Spatial velocity tracking error | 41.650 mm/s | 45.681 mm/s |
| Intended path distance | 5.98937 mm | 5.97983 mm |
| Native desired-up error | 0.61527° | 0.60245° |
| Active root X-velocity change | −39.687 mm/s | −43.886 mm/s |
| Active whole-COM X-velocity change | −12.699 mm/s | −14.224 mm/s |
| Later local velocity-error peak | 107.139 mm/s | 106.553 mm/s |

H−N root velocity is [−4.199,+1.297,+0.246]mm/s and whole-COM velocity
[−1.524,+0.779,+0.509]mm/s. The extra X change is10.6% of N's 100 ms X change,
in the direction of worse immediate velocity error. Path−0.00954 mm is below
the predeclared 0.2 mm descriptive floor, while velocity and 0.01282° native-up
changes exceed theirs. Reporting floors 0.2 mm/s/0.2 mm/0.01° are engineering
conventions, not statistical significance or acceptance tests. Whole-COM versus
wheel-centre relative motion remains a kinematic decomposition, not separate
cause percentages.

At first changed command, actual H−N equals only the support difference
[+0.00031436,+.00109393,0,0,0]. Transition, heading, fade and clipping remain
zero in both arms throughout the active window. By 105.630 s H−N support
[+0.023101,+.037616,0]N m is substantially offset by live LQR
[−0.020907,−.032644,−.007204]N m, leaving actual
[+0.002194,+.004972,−.007204]N m. Feedback is responding to the changed state;
these cancelling terms do not independently assign physical causation.

Release and tail are separate outcomes: local peak is only 0.586 mm/s lower
and 5 ms earlier, while native-up peak slightly rises1.25829→1.26134°.
At106.3 s velocity error 8.4056→8.3017 mm/s and path 8.3908→8.3166 mm.
Do not replace the pre-release primary endpoint with these tiny later benefits
or claim faster full-route recovery. There are no 133 s data in this pair.

Independent recorded-state kinematics, native support formula, command ledger,
prefix and force checks pass 162 array comparisons/289,188 scalar values,
maximum discrepancy8.26e−13. Support formula error ≤3.33e−16. All-trace1 ms
force/COM closure RMS N 0.294/H 0.296 mN; force×dt is sampled quadrature. No clipping
in captured interval.28 selected synthetic/contracts across four files pass
(12 runner/6 primary/6 independent/4 media), with repeated stages overlapping.
This is not the full repository suite or hardware validation.

Setup history retains the untested method-descriptor fix, exact tested runner
stages, pre-array both-arm time-grid check and media receipt-path correction.
The inherited metadata labels/validation-pending flag are qualified by final
outcomes and closed receipts. Sources are frozen before their relevant data
read; no outcome tuning or second physical pair follows.

Decision: keep original native LQR/momentum-observer/feedforward. This short
hold modestly worsens immediate velocity response and leaves the larger later
excursion almost unchanged. It does not support a permanent holding freeze,
prove the support formula correct for every later instant, or settle the full
physical origin of the remaining balance response. Preserve it as a negative
causal result. No new estimator, camera, gain change or default promotion.

[I-89 narrative, video, findings PDF and reproduction](iterations/2026-11-28/holding-feedforward-probe/README.md).


## 34. I-90: model accuracy gate stops the proposed gain redesign

Motivation: native lean/holding torque follow inferred contact, but the gain
library is flat-ground designed. This is a plausible reason to examine local
recovery feedback, not an established cause of the remaining velocity excursion.
Validate the model before choosing a coherent gain design; retain I-51/I-52's
mixed flat-bank rephasing, I-57's differential input-response validation,
I-59's null startup-row swap and I-87/I-88's rejected rate-target variants.

Use the existing EstimatedPlanePredictor unchanged, private MuJoCo 3.16.0 and
original offroad mocap-plane/clipped-contact model. The measured source mirror
is not integrated. At each of 46 native I-89 N starts, 105.520–105.745 s, supply
current simulated q/v, inferred contact point/normal/load/friction; fit under
the previous applied command and predict the current applied command for 5 ms.
Endstates span 105.525–105.750 s. Original I-76 eight, shaft −1 rad, yaw 158°,
rough-stress Mars Gazebo/DART records retain original 0.30 m/s design/gains
and 0.60 m/s belt operating caps. Future terrain, physical contacts/forces and
future states are not forecast inputs. This is not a continuous 0.230 s
forecast; exact current state is supplied again at every anchor. Nominal
nonzero motion is preserved rather than forcing an equilibrium approximation.

Before outcomes, fix all-anchor accuracy/informativeness/improvement gates.
RMS dynamic errors must be within max(floor,20% of actual increment RMS),
maximum within max(floor,35% of actual maximum). Linear RMS/max floors are
0.2/1 mm/s; world-angular floors 0.002/0.010 rad/s. Both actual groups must
exceed RMS floors and the predictor must improve over constant velocity/rate
by at least 20%. Up-direction endpoint RMS/max limits are 0.01°/0.05°.
Calibration misses are diagnostic and never a sample exclusion. These are
engineering adequacy assumptions, not hardware noise or a stability proof.

All 46 predictions and eight integrity checks pass. Four dynamic-error checks
fail, producing **STOP_LOCAL_MODEL_INADEQUATE,14/18 total checks pass**:

| Error across all holds | Measured error | Allowed error |
| --- | ---: | ---: |
| Linear increment RMS | 2.05645 mm/s | 0.71972 mm/s |
| Linear increment maximum | 10.45993 mm/s | 3.90119 mm/s |
| World-angular increment RMS | 0.00654535 rad/s | 0.00343109 rad/s |
| World-angular increment maximum | 0.01944554 rad/s | 0.01411006 rad/s |

Actual increment RMS is 3.59861 mm/s / 0.01715547 rad/s. Remaining errors are
57.15% / 38.15%, versus a 20% relative RMS requirement. Preserve partial utility:
42.85% / 61.85% better than constant velocity/rate. Up-direction RMS/max passes
0.00110046° / 0.00297096°. Position RMS is just 5.74 micrometres, illustrating
why short reset-to-measurement pose agreement can hide wrong velocity changes.

Worst errors occur in 105.520–105.525 s, containing the contact-free solve
ending 105.525 s; another empty solve ends 105.724 s. Yet the following
20-hold loaded early window also misses RMS criteria: 0.776 versus 0.410 mm/s
linear, 0.003519 versus 0.002310 rad/s angular. No good subset replaces the
failed primary screen. All 46 plane fits bracket; 45 meet tolerance. The
105.525 s fit misses by +6.02309 N (16.57092 inferred/22.59401 private), AFTER
the worst prediction. Do not attribute the preceding peak to that later fit.
This exposes a private estimated-plane/contact-response gap against Gazebo,
without separating terrain approximation, solver/contact dynamics or other
model assumptions and without establishing observer or gain causation.

Independent reduction agrees on 20 scalars and ten decisions within 1.23e−15.
Actual native feedback/error and tangent-vref reconstruct exactly; −Kerror
within 2.22e−16. This verifies implemented bookkeeping, not appropriate gain
choice or complete observer/reference/gain-schedule dynamics. No raw A−BK
stability certificate follows. Twenty-nine selected contracts pass: nine
prediction, twelve evaluation, eight independent; repeated earlier stages
are overlapping checks, not additional tests or a full repository suite.

Preserve setup corrections: first execution exits before prediction because
float64 precision time was compared with float32 compact time. Source confirms
same-row serialization; corrected exact dtype-cast equality still rejects a
row shift. Exact stage01 source/failure and stage02's two additional clock
tests are retained. A pre-registration external-path typo is corrected before
freeze. The independent strict informative-floor boundary is corrected before
outcomes, preserving the earlier seven-test stage and adding one boundary test.
No model, gate or parameter retry is made to pass.

Decision: honor the necessary model gate and do not calculate a candidate gain
set or run a new Gazebo pair in this iteration. Keep native LQR, observer and
feedforward. This is a failed model screen with partial predictive utility,
not a failed redesigned controller or evidence that LQR recovery cannot improve.
A future adequate model or separately declared empirical tuning method is
required before claiming a model-informed gain improvement.

[I-90 findings PDF, plot, reports and exact source stages](iterations/2026-11-28/local-balance-response/README.md).


## 35. I-91: broader fixed-baseline trajectories and required rotation settling

The user requests more trajectories with the best tested baseline and explicitly
requires path following, balance, goal arrival AND rotation settling before
calling the result acceptable. Keep native gain-scheduled LQR, momentum observer,
inferred-contact rolling/holding feedforward and native 120 ms geometric preparation.
No heading helper, camera, new estimator, gain redesign or other method change.
Original 0.30 m/s model/design/gains remain; physical/mirror operating caps 0.60 m/s.
Body q/v are exact simulated state as permitted; live contacts/loads/normal are
inferred. Solver contacts and terrain are offline evaluation-only.

Nine fresh Gazebo/DART episodes use the original I-76 map/sites and references:
straight/quarter-turn arc each 45 s (3 s startup,32 s motion,10 s goal hold),yaw 113°;
eight 133 s (3/120/10),yaw 158°. Every route starts at shaft −1/+0.3/+0.9rad.
The eight retains its rough-stress classification outside the original moderate
terrain screen. This is one tested map patch, not coverage of the entire yard.
All nine run regardless of performance. Lead eight−1 exactly reproduces all 79
old I-82 B060 fields/26,601 rows before the other cases; numerical bank identity is
common while instantaneous scheduled gains/configurations may differ normally.

The required final 2 s bands are goal ≤20 mm, XY speed ≤20 mm/s, native-up ≤2°, absolute
tilt ≤15° AND total platform angular-speed norm ≤0.05 rad/s (2.865°/s). Norm is
frame-invariant and includes yaw/tilt rotation; no target yaw direction is
required. Historical world-Z-only four-condition settling is separate. Fixed
full-run bands: moving path RMS/peak 50/150 mm, timed RMS 75 mm/full peak 250 mm,
native-up peak/RMS 10°/3°, absolute tilt 25°, XY speed 0.5 m/s, 50 ms wheel-centre 3D
acceleration 8 m/s². These are predeclared simulation demonstration preferences,
not hardware limits/stability guarantees/user visual approval. A ten-second
hold failure does not prove rotation could never stop after a longer wait.

All 9 physical runs complete without physical failure. All final goal points are
within 13.245 mm. Seven hold final position/speed/balance, two also meet required
full angular stop, and only **arc +0.9** passes all motion and stop checks:

| Route/start | Path RMS/peak mm | Final goal mm | Final2s angular max deg/s | Position/speed/balance held | Full stop | All screens |
| --- | ---: | ---: | ---: | --- | --- | --- |
| straight−1 | 39.53/151.01 | 8.001 | 16.965 | No | No | Fail |
| straight+.3 | 32.57/124.60 | 1.265 | 17.259 | Yes | No | Fail |
| straight+.9 | 18.32/59.72 | 2.131 | 16.742 | Yes | No | Fail |
| arc−1 | 10.91/33.38 | 1.956 | 28.950 | No | No | Fail |
| arc+.3 | 7.75/25.33 | 13.245 | 4.811 | Yes | No | Fail |
| arc+.9 | 13.54/39.13 | 7.279 | 0.207 | Yes | Yes | Pass |
| eight−1 | 15.20/44.29 | 0.877 | 6.148 | Yes | No | Fail |
| eight+.3 | 32.21/231.45 | 0.354 | 3.124 | Yes | No | Fail |
| eight+.9 | 32.76/228.55 | 7.066 | 2.846 | Yes | Yes | Fail |

Eight−1 fails only rotation, with historical world-Z 6.095°/s versus total norm 6.148.
Eight+.3/+.9 have timed peaks 291.47/297.67 mm and speed peaks 0.649/0.643 m/s;
+.9 also has native-up peak 10.237°, above 10°. Its goal angular speed is only
narrowly inside 2.865°/s, not an overall success. Straight−1/arc−1 final 2 s speed
peaks 46.6/79.4 mm/s fail despite small final positions. The straight−1 path
peak misses 150 mm by ~1 mm; retain this plus its substantive stopping failures.
All 9 moving RMS path/timed bands pass, illustrating why averages/endpoints alone
miss large departures and continuing rotation. Clipping is 0.145 s straight−1,
.010 s straight+.3, .720/.675 s eight+.3/+.9; other cases zero. These data do not
causally blame clipping or contact estimation for all motion/spin.

Primary and independent match 171 scalar metrics and 117 corresponding decisions,
maximum discrepancy 6.64e−12. Integrity checks pass across all 9 cases, with one frozen bank identity.
Forty-two selected contracts pass (13 runner,13 evaluation,8 independent,8 media),
with overlapping old stage reruns not added. This is not the full repository
suite. Source/definitions/inputs are frozen appropriately before physics or
before downstream arrays; no outcome tuning, case exclusion or default change.

Technical history: the lead writes complete valid data/outcome/parity/manifest,
then its final stdout JSON raises on NumPy bool. Actual exit 1 and traceback stay.
Root verifies all 540 manifest members and all 79 parity, reuses that physical episode
without rerun. Safe-console-only fix plus one contract is frozen before remaining 8
processes, which exit 0. Lead source is stage01; later source stage02. Stage02 binds
101 sources/80 inputs and recovery proof. This is nine completed physical episodes,
not nine clean process exits or a tenth lead retry. Preserve pre-array verifier
receipt-key correction and media planned-versus-recorded coverage qualification.

Decision: **LIMITATIONS_REMAIN** under the user's required combined screen.
Keep the baseline fixed. A scoped successful arc and repeatable near-goal return
are valid presentation evidence, alongside rotation/phase/transient limitations.
Do not call all objectives reliably solved, promote a new default, or automatically
resume estimator/controller experimentation. User visual acceptance and the
choice to end project iteration remain separate. Full 2× three-column videos
include all original schedules and goal holds, with no progress realignment,
body stabilization or extra simulated motion; raw recorded Gazebo poses only.

[I-91 three videos, findings PDF, all cases and exact source stages](iterations/2026-11-28/baseline-trajectory-suite/README.md).


## 36. I-92: what the four supplied baseline video frames actually show

This is retrospective analysis of the unchanged I-91 Gazebo/DART B060 native
recordings. No new physics integration, gain tuning, estimator or acceptance
threshold. User frames are physical times eight 103.90 and 35.40 s, straight
20.80 and 22.40 s; videos play at 2×. The phase typed +9.0 is +0.9 rad. All
prior I-91 motion and settling failures remain.

At late-eight 103.900 s, physical pressure is shell B 9.84 N for +0.3 and
shell A 18.20 N for +0.9, with zero belt pressure in that last-solve sample.
The observer selects belt B/A. Preceding held belt commands are +0.373/+0.342
m/s; the HUD commands act afterward. In +0.3, the preceding 0.373 is incoming
preparation, while the new 1.075 request follows a switched feedback mode.
Nearby actual shell/belt switching and LQR requests near 1.8 m/s clipped to
0.6 are real. Do not infer that a belt is loaded whenever its command is
nonzero, or that it never contributed earlier.

After returning to shell support, native up error crosses 2° at 102.890 s
(+0.3) / 102.565 s (+0.9), while desired up has changed only 0.0030°/0.0023°.
Lateral speed exceeds 0.05 m/s at 103.105 s versus renewed physical belt
pressure at 103.220 s in +0.3. Both crossings occur at 102.760 s in +0.9,
with ordering unresolved within 5 ms. Initially the body departs from an
almost fixed desired lean. The inferred belt-family assignment in +0.3
occurs at 103.210 s, before physical pressure at 103.220 s: disagreement is
not consistently late. Coupled balance loss, contact switching and saturation
are observed; computation delay and isolated belt-force causation are unproved.

At eight +0.9, 35.400 s, shell A/B both carry 3.165/14.974 N at local x =
+9.9955/−10.0045 mm, matching the two ±10 mm equatorial rim boundaries. The
ideal spherical footpoint lies in the gap. The observer sees 3.141/14.957 N,
with equivalent-point error 0.195 mm. The HUD's shell B label shows dominant
support, not a complete family list. An equivalent point between the rims
is a resultant, rather than a third physical contact. Actual speed stays
below 1 mm/s while desired speed exceeds 10 mm/s from 28.115–38.400 s, then
it escapes; speed at 40 s is 118.3 mm/s. Belts are zero; joint torques are
nonzero and unsaturated. This is meaningful simultaneous loaded contact.

Its averaged XY map condition of about 1.16 is well conditioned. Separate
frozen-pose kinematics give native-reference vertical point velocities
+1.891/−1.521 mm/s. With body angular reference fixed at zero, the best 3D
joint fit still leaves a combined 2.405 mm/s residual (native 2.431). This
suggests contact compatibility matters beyond the mean XY allocation; it
does not prove the complete dynamic cause or permanent jamming. Normal
projections use a shared aggregate normal; individual rim normals are absent.
The full 3D residual is independent of that choice. Body rotation, support
transfer or slip can enable escape, as observed.

At straight 20.800 s, all phases physically load shell B. Their cross-path
velocities are −17.3/+19.4/+47.3 mm/s for −1/+0.3/+0.9. At 22.400 s, −1/+0.3
still load shell B with belts zero; +0.9 loads belt B 18.190 N. Its cross error
+47.0 mm and cross velocity −34.2 mm/s show return toward the line. +0.3 is
returning in both supplied frames. The three histories differ:

- **−1:** the shared I-77 burst occurs at 20.430–20.585 s. Raw references are
  +26.056/−91.896 rad/s and condition 571.82 at 20.585, with correct contact
  and point error 0.140 mm. The joint-velocity LQR block requests
  +5.473/−7.324 N m; total +4.741/−7.190 clips to +1.5/−0.6 N m. Direct
  comparison with actual I-77 causal native data gives an exact state,
  reference and pressure prefix through 20.995 s. Emitted input first differs
  at 20.685 s, state at 21.000 s. The old 0.30-cap cluster intervention reduced
  the later peak 148.934→21.979 mm, evidence of contribution in that trial.
  Current 0.60-cap peak is 151.014 mm at 22.575 s. No new causal trial or
  universal cure is claimed.
- **+0.3:** an earlier 18.940 s spike has condition 822.12, references
  +5.680/−18.306 rad/s and shell request −1.283 clipped to −0.6 N m. Later
  transfer oscillation precedes the 124.601 mm peak at 20.560 s, then return.
  Separate causal contributions remain unresolved. Current and old states
  and pressure exactly match all 45 s despite 43 changed emitted belt rows;
  six have precommand belt pressure. Do not label them all unloaded or infer
  interval traction from instantaneous pressure.
- **+0.9:** condition stays below 4.08 and references below 2.114 rad/s in
  16–25 s. At 20.470 s, measured shell B speed is 7.619 versus reference
  1.688 rad/s, outward cross speed 129.7 mm/s, correct assignment, belts zero
  and no clipping. First belt pressure is 20.855 s, after departure starts.
  The peak is 59.718 mm at 21.830 s; loaded-belt motion at 22.400 s returns
  toward the path. Its complete preceding force cause remains open.

Known-model Jacobian identities separate measured root translation, horizontal
root angular motion, vertical spin, shaft and shell rotation at physical
pressure points. At straight 20.8 s, loaded shell point XY speed is below
0.5 mm/s in all three cases despite lateral body motion, consistent with
rolling. At eight 103.9 s, measured shell rotation kinematically balances
much of the lateral translation. This does not decompose forces or prove
which motor caused acceleration. Belt-loaded carrier-point results omit
material speed and are not complete slip measurements.

Exact source/input hashes precede each reduction. Six full-case command timing,
ledger and clipping checks pass, as do twelve frame selections and point
identities within 1.11e−16 m/s, independently reviewed. Straight stateless
support reconstruction matches loads/points in 5,403 rows. MuJoCo 3.16.0 is
used for kinematics/Jacobians only, with no new physical rollout or contact
solve. Saved last-solve pressure at 5 ms sampling is not complete interval
force; individual normals/vector forces are missing. No full-repository
suite result is claimed. The earlier PDF/source remains preserved before
expanded stage 02. Compact reports are tracked, with a full local audit bundle.

Decision: retain the baseline and I-91 score (nine completions, one of nine
passes all screens). Distinguish reference feasibility, two-rim compatibility
and the late-eight balance/contact-mode event. This audit starts no further
controller, estimator or tuning campaign.

[I-92 findings PDF, timelines, sources and reproduction](iterations/2026-11-28/video-event-audit/README.md).


## 37. I-93 proposal: measured belt load as support verification

The user proposes force sensing beneath each belt module to prevent departure,
not merely return afterward. This is a design proposal only: no implementation,
saved-state replay, simulation, hardware data or measured improvement.

Keep the original LQR, momentum observer, contact feedforward and geometric
preview. Additional per-belt load information would constrain the shared
contact records before rolling references, gain scheduling, holding torque and
handover. It does not change motor actuation to force control. A reliable low
load should prevent substantial unsupported belt-support allocation, while
unloaded belt preparation remains allowed. As measured load rises, transfer
weights and references consistently. Distinct contact-on/off thresholds,
measurement confidence and a low-latency filter are proposed; no thresholds or
delay values have been selected. Existing gain interpolation does not guarantee
smooth commands or stability. A loaded belt does not imply no slip, exclusive
support, exact contact location or correct command direction.

The sensor must isolate each belt's mechanical load path. A common-carrier
sensor can also see transmitted shell loads. Module gravity, inertia, drive
reaction and any preload crossing its mount require compensation. Current
belts are carrier geometries, not separately instrumented modules. No real
sensor output can be claimed from existing pressure aggregates alone; rotating
geometry also makes the suitable sensing axes a design question.

I-92 mode disagreement makes this measurement relevant, but lean tracking
already deteriorates on a shell before renewed belt contact. Straight −1 has
unreasonable rolling references with correct contact assignment; its feasibility
problem remains. The two-rim gap stall also has accurate contact estimates and
no belt loading. A belt sensor is therefore not an established cure for all
departures. Earlier mixed/rejected allocation candidates remain in the record.

Proposed next diagnostic: first audit whether adding only ideal belt loads
changes wrong support routing and problematic command transitions on saved
states. Label simulator summed belt pressure an oracle upper bound, not a
modeled real sensor. Do not also give exact points, normals, shell loads or
future terrain. Replay cannot establish the trajectory after commands change.
If useful, predeclare a matched live baseline/ideal-routing comparison on the
same phases/routes, then evaluate a realizable noise/delay model if warranted.
Keep I-91's motion, balance, arrival and full rotation-settling screens, and
inspect departure/recovery and command continuity. No such comparison is run.

[I-93 proposal, source locations and primary references](iterations/2026-11-28/belt-load-sensing-proposal/README.md).


## 38. I-94: a resting-rim hold can prolong requested travel

The user requests solving the two-rim gap pause and attributes departure to
control. I-94 tests one existing rule before proposing more sensing. Native
already creates separate rim records and stacks separate world-XY rolling
constraints; I-92's averaged-map condition was only a diagnostic. No claim that
the native controller ignores the second loaded rim is justified.

Native `_rim_support` requests axial-normal hold near the gap when each shell
has over 5% of load and actual speed is below 0.02 m/s. Holding this component
avoids stationary positive feedback: load shifts on two rims change a
wrench-equivalent direction even without terrain change, which can produce
further leaning toward the loaded rim. That protection does not distinguish
a requested stop from requested travel. It may stabilize an unwanted rest.

One registered native/release Gazebo/DART pair uses original I-91 eight +0.9,
yaw158°, rough-stress site, 0.60 operating belts and original0.30-based gains.
Both physically stop at45s on the unchanged133s reference. Only in[25,40)s,
when nativehold is true and requestedXYspeed>0.01m/s, release passes false for
hold_axis to the estimator. Keep0.2s rimfilter, LQR, observer, rolling/holding
feedforward, preview, contact records andlimits. Filter changes naturally
affect lean, holding andpreview plane; not a lean-only or force-only probe.
The clock gate is diagnostic, not a deployable policy.

Both actual exits0,45s/9001rows, no reportedfall. Each records12500 physical1ms
solves. Native all79 I-91prefixfields are bit exact, with declared shortened
terminalheldmask. Treatment physical/observer inputs match through first changed
command27.905s; firstphysicalstatechange27.910. There are291suppressedholdrows.
Protocol/source/input hashes remain unchanged; no production/default change.

| Measure / window | Native | Release moving hold |
| --- | ---: | ---: |
| Low-motion sampled span |10.285s|1.155s|
| Low-motion sample exposure25–40s |10.290s|1.165s|
|25–40s path-distance peak |86.54mm|14.63mm|
|25–40s timed-error peak |227.31mm|38.85mm|
|Whole45s absolute tilt peak |8.38°|11.37°|
|Whole45s 50ms acceleration peak |2.214m/s²|5.204m/s²|
|Whole45s full angular peak |33.29°/s|59.57°/s|
|Clipped-command exposure |0|0.380s shellB|
|45s timed error |6.76mm|23.86mm|

Native low-motion span28.115–38.400s becomes28.115–29.270s. This establishes
a causal contribution of the held-normal rule and its downstream response to
the long pause in this case. It does not mean released raw direction is a more
accurate terrain normal. Own-target up error improves, but target differs:
candidate peak error to saved-native target9.055°, with greater absolute tilt.
Do not score the candidate as unchanged or uniformly improved balance.

At40s timederror129.62→14.26mm; later motion becomes sharper. Candidate angular
peak occurs41.305s andaccelerationpeak42.040s. Both arms already have native and
passed holdfalse at39.995/40/40.005s, so the clock boundary does not directly
flip a hold flag. Do not automatically blame later oscillation on abrupt40s
restoration. It reflects different later control/contact histories. Neither
45s state is a goal hold. Whole-prefix path peak95.38→34.56mm still improves;
retain this benefit along with regressions.

New native1ms forces confirm only admitted shellcontacts in fixed30–38s, no
belt/bodycontactrows andno zero-pressure/nonzero-tangent rows there. At35.4s
normal loads3.165/14.974N andall6actualcontactnormals areidentical. Allsigned
forces are retained regardless ofpressure. Twozero-pressure tangential shellB
rows do occur at28.115s entry, so do not extendabsence toallentry instants.
Independent frame/window force reconstruction matches exactly. Exportedforce
samples are not exactimpulses. Thisfinding is local to the gap, not allhandover.

Independent policy, prefix, normal/clock andsubstep held-input checks pass.
Primary/independent agree on115 shared scalar metrics within2.66e−12. Ten
runnercontracts andfourseparate arithmetic/timingcontracts pass, not a fullrepo
suite oradditionalphysicaltrials. Accelerationwindow definitions differ near40:
primaryends-in-window vsindependentbothendpoints-in-window. Nativeafter40
max1.857/1.334m/s² differs for thatdeclaredreason; whole-prefix valuesagree.

Decision: keepnative baseline; ablation notadopted. A cleaner proposed control
would explicitly shift bounded posture/load to release a rim during persistent
two-rim travelstall, thenblendback, retaining estimatorrestprotection. Trigger,
direction/amplitude/rate/limits andall-phasefullroute/goalscreen remain
unimplemented. No shellforcesensor isneeded to establishthis rule's effect.
I-93sensorproposal, late-eightdeparture andstraightreferencefeasibility remain
separate. I-91's ninecompletions/onefullscreensuccess remain unchanged.

The original pre-outcome27–42s recordedposemovie is preserved. A posthoc
extensionthrough45s explicitly shows laterregressions. Its firsttailstage had
a wronggeneric45s caption saying theunheldemittedcommand actsafterward;
preserveit andcorrectonlytheterminalcaption in a newmediastage. No physics or
data changed. Use thecaption-corrected extendedfilm in theindex.

[I-94 findings PDF, full comparison and exact evidence](iterations/2026-11-28/gap-hold-probe/README.md).


## 39. I-95: bounded gap transfer and reference headroom, both rejected

Two separate matched pairs use native LQR/observer/feedforward/120ms preview,
exact simulated body state and inferred contacts, .60m/s experimental operating
belt caps with unchanged original gain design. Four45s runs complete. G eight+.9
is a prefix of133s; R straight−1 includes full goal hold. No new sensor/camera.

G keeps native rim-normal hold and adds a persistent-stall posture offset up to
2.5°, requested rate.8°/s, smooth return and guards. It shortens the sampled
pause10.285→2.815s and timedpeak227.313→83.436mm, but tilt8.377→11.391°,
acceleration2.214→5.655m/s², totalω.581→1.093rad/s, new.310s clipping and
45s timederror6.759→37.857mm fail five paired checks. Return31.190s/idle36.520s;
extraoffsetonly.000407° at38.285tiltpeak while native target11.052°. Later native
target rate reaches172.867°/s with negligible extraoffset. Earlierhistorychanged;
correctcontact and inactiveoffset do not establish a complete forcecause.
A small added offset does not bound the total target or physical acceleration.

R represents current command as u(a)=u_zero+ a*K_jointref*r, intersects allfive
pre-sync input bounds for0≤a≤1 and keeps largestfeasiblea with20/s recovery.
No feasiblea means explicit nativefallback. Measuredrate damping, balance/position
feedback, K and holding/rollingFF are retained. Actualused vref is mutated before
native feedback and nominal integration; this is not the older feedback-only
ablation and not globally constrained LQR. Sync/fade/finalclip remain evaluated.
Straight−1 localpathpeak151.014→68.622mm and final2s goalmax10.619→1.511mm,
speed46.562→.108mm/s improve. Later50msacceleration4.613→6.740m/s² fails the
fixed5.074limit. Its32.120peak spans32.070–32.120; a=1 throughout31.8–32.4,
lastchange20.815. Mode/gain changes with correctbeltA occur, but forcecause is
not isolated. Final2s totalω4.701°/s stillfails2.865°/s. Goal distance is distinct
from.709mm final2s geometricroute distance; endpointgoal1.333mm.

Both STOP_FEATURE_INITIAL_REGRESSION; no broader/combined I95 test or default
promotion. Native all79 parity closes, candidates match before firsteffect.
Firstcommand/state: R20.430/20.435,G28.345/28.350. Independent reductionsagree
R296scalars/17decisions,G266/11,max8.88e−16. FocusedG9/R10/runner8/independent4
contracts are separate scopes, not a fullsuite or additional physical trials.
An initial same-plant-access setup guard abort before any command is preserved;
four successful episodes follow the correction under a new frozen source stage.

Late-eight R firstsavedaction103.615 follows102.760departure. Separate I96 tests
shell gains interpolated across missing flat-support calibration regions. It
restricts loaded-shell lookup to a contiguous existingcalibrationbranch matching
cos(actualshaft) sign while retaining nativephasecoordinate and ordinaryshaftrow.
The combined cos(shaft)*(K_Aroll+K_Broll) directreactionproxy changes in saved
examples; fullcontact-mediatedauthority/stability is unproved. A timegate
101.8–104.2 on the full133s originaleight+.9 isolates this hypothesis. It is not
an adopted controller or a robust configuration-based fix. Currentbaseline is
retained; the usergoal of fixingboth gap/deviation is not yet met.

[I95 results, plots and videos](iterations/2026-11-28/gap-recovery-and-reference/COMPLETED.md).


## 40. I-96: simple shell-gain branch restriction does not fix the departure

The original eight+.9,yaw158°,freeheading B060 route is run full133s with native
N and restrictedlookupS. Nreproducesall79 I91fields exactly. In[101.8,104.2),S
keepsnativeeffectivephase butrestrictsloadedshellcalibration toexistingcontiguous
cos(actualshaft)-signbranch, interpolating/clamping there. Beltfamilylookup,
loadweights, ordinaryshaftrow, observer/reference/error/FF/preview/bounds stay
native. Allnonordinaryshaft gainrows/columns change, includingbeltfeedback;
this does not isolate just one roll entry or its sign. The combineddirectroll
proxy doesnot modelfullgroundcoupling or proveclosedloopstability. Nearzero
lever/missingbranch fallbacknative; no gainrate/robustness guarantee.

Both scientificrecordings complete133s/26601states with no reportedfall. Sgain
changes218rows, firstcommand102.115/state102.120s. Event101.8–106.5 pathpeak
228.549→235.000mm, nativeup10.237→10.782°,tilt14.435→15.220°,50msaccel
6.971→8.982m/s²,totalω4.243→5.020rad/s worsen. Clip.675→1.070s. Fulltimedpeak
297.669→264.468mm and final2s goalmax7.066→.387mm/totalω.049673→.011785rad/s
improve. Both already pass strictfinalstop; bothfailfullroutepath/timed/up/speed,
Saddsnewaccelerationfailure against8m/s². Rejectrestriction, keepnativebaseline.
A timegatedcausalprobe isnot a deployableconfigurationpolicy. Negativeoutcome
rejectsthiscandidate, not prooforiginalbankisadequate orcontactestimationsolecause.
The gapbefore101.8isunaffected; robustfixesforbothrequestedissuesremainunresolved.

Sourcehistory:11feature+6runnerfocusedcontracts pass; independentmetriccontracts
are a separatescope, not fullrepo tests. Featurestage01 floatinggate boundary
correctedbeforephysics tocontrolindices20360≤i<20840. Frozenprimarydefinitions
areunchanged; afterlaunch/beforearrayreads a separate stage02reducer fixes a
nestedgain-change diagnosticaccessor, preserving originalboundsource. S's
inheritednativefeedbackboolean meansstrictnative-reference+declaredused-Kmap
validation, not unchangedgainlookup. Actualsidecarguards qualifyintegrityclaims.

InitialNvalid, then initialS process/launcher exits143 afterlastconsole131.995s;
no arrays/summary/featureledger survive. Causeunknown; no recordedfall/traceback.
Retainasseparateinterruptedattempt, notcompletedscientifictrial. S-onlyretry uses
identicalfrozen source/parameters andvalidN, completeswithobservedexit0. Two valid
recordings and one interruptedattempt, not three completedexperiments. Fixedfilms
cover100.5–106.5event and123–133goal at1×; no post-outcome selectionofbestseconds.

LaterGgaprecoveryaudit finds40.8–42.3s native targetrates>60°/s outside equatorial
rimgeometry, no rimmodetoggles, smallgainsteps; classifier73.479–99.819mm vs12mm
band. Do not widenrimlabelto coverit. I43globaltiltshapingalreadyhadregressions.
Correctequivalentpoint/familydoesnot meanintrinsicnormalistruegroundnormal.
A separateconditionedcontrolnormal sharedonlybyattitudetarget/staticsupportFF
is a proposedfutureprobe, notimplemented,tested oradopted. Itcanlagrealcontact
andworsenbalance; no promise toremove the sustained11°target.

[I96 full evidence, plots and video](iterations/2026-11-28/gain-branch-consistency/README.md).


I96closure: independentreductionagreeson341comparisons; bothcaptures3500substeps/
700completeholds/0failedholds. Final17feature/runner and4separatearithmeticcontracts
arefocusedscopes, notfullsuite. Fixed121/201frame event/goalfilmsdecodeallframes
andmatchrawposes/clocks; terminal133scommandisunheld. PDFstage02onlyimproves
result-firstreadingorder/spacing, retainingstage01andunchangednumericreports.


## 41. I-97: conservative extra torque is delivered but mostly countered

Userauthorizes the command-strength diagnostic after observing the gap. Keep
nativeLQR/observer/hold/posture/ref/FF andoriginalcaps, useobservabletwo-rimstall
triggerwith.25sdwell. Addthreejointtorques .1*cap*tanh((rate_ref-rate)/.2rad/s),
max[.15,.06,.06]Nm, .5rise/1active/.5return, onetrialperreset. Nativetotalpresync
headroomhaspriority; Eloggedseparatelyfromnative−Ke/support/sync. No extra belt
input, capchange, passivity/stability orfullcommandslew guarantee.

Two45sGazebo/DARTeight+.9/yaw158 recordings complete9001states, Nall79I91prefix
exactexceptterminalheldshortening. Stall10.285→10.205s andlocaltimedpeak227.313→
226.191mm failbenefitlimits5s/159.119mm. Allnineotherpairedchecks pass: tilt8.377°,
angular.581rad/sunchanged, clipping0, accel2.214→2.143m/s², wholepath95.380→93.117mm,
45timed6.759→6.806mm. StoplabelgenericINITIAL_REGRESSION meansinsufficientbenefit
here, notadversesafety. Prefixdoesnottest133sarrival/rotationstop. Keepbaseline.

Extraactuallyapplies399rows28.345–30.335, firststate28.350; peak[.119057,.012782,
.011691]Nm, noheadroomprojection/slewoverride/trackingopposition. Posthoc29/30s
sourcedsnapshots showstrongcounteraction: at29shaftextra+.11837 vsnativecommand
change−.12506Nm, netapplied−.00669. Attitude-feedbackdifferencealone−.12244.
At30extra+.09637/nativechange−.10479/net−.00841. Translationnegligible. These
closedlooptermdifferencesarenotindependentforcepercentages. Unchangedposture
controlcountershelper; nullresultisnotproofmotorcapacityisadequateoreverystronger/
longerpulsefails. Fasterapproachnot tested. Cooperativebalance/loadtransferis
stilldifferentfromadditivetorque. Noamplitudesweep/broader/defaultpromotion.

Independent460scalars/31booleans/all11gatesagree,max2.22e−16; two15000substep/
3000holdcaptures nofailedhold. Focused20feature+6runner+4primary+2independent
contracts arescoped, notfullsuite/overlappingrepeatedcounts. Full45s2×moviehas
451decodedframes; mediacodefreezeafterNlaunch butbeforeoutcomereads/Elaunch,
withfullselectiondeclaredearlier. PDFstage03addsregisteredposthocinterpretation;
priorstagesretained. No new force/current sensor or body-state estimator.

[I97 full result, PDF, video and sources](iterations/2026-11-29/gap-drive-strength/README.md).

## 42. I-98: individual drive targets and later belt forces are lateral

Read-onlyaudit ofexistingI95N/Rstraight−1,yaw113°,B060,20–24s. No newphysics.
Each801controlstatesand4000captured1mssolves. Nall79I91exact, locator/rollingrefs
reconstructexactly; LQRdecompositioncloses1.8e−15. Onlymj_kinematics/comPos/Jac
used; forward/dynamicsforbidden. Before-arrayregistrationpreservesfixedhold
windows20.430–20.590clusterand20.590–21.000transfer. Threefocusedcontracts,
initialfloat-equalitytestfailureandtolcorrectionretained.

Desiredbodycross≈0 butat20.585shaft/shellBkinematicreferencecontributionsare
+.874579/−.874579m/s. Intendedsumzero; requestedrates+26.0559/−91.8959 vsmeasured
+2.1117/−2.5227rad/s. Newclippedtorques+1.5/−.6Nmactafterstate. Actualcrossat
thatmoment+.023773m/s is towardpath, notnetoutwardinstruction. Poorindividual
tracking/clipcanbreakcancellation; torquesarenottreatedasvelocities.

AllnonzeroadmittedforcesinearlyclusteronshellB. Latertransferbeltspeedandbelt
forceoverlap134rows; compatiblebeltrootcrossreaches−.589507m/s towarddeparture.
Sampledbeltcrossforce×1ms net−.997301Ns vsopposingshell+.735146Ns. Beltincludes
normal−.364262andtangent−.633039Ns; do notattributealltoactuator.25zeroN/nonzeroFt
beltrows contribute−.198935Ns andarenotdiscarded. Admitted/rejectedseparate;
forceonwheelworldsampledafter1mssolve, notexactsolverimpulse/hardwareevidence.

At20.8lastsolvebeltforce0/shellBforcepresent, measuredcross−17.339mm/s; compatible
joint+3.043andbodyrotation−20.410mm/s explaincurrentmotion. Nearbyhistorystill
includesloadedoutwardbeltforces. Existing20.685snapshothastruebeltB18.062N,
newbeltcommand.3082=.2881LQR+.0201rollingFF,0sync/fade; mostLQRcontributionis
orientation/rate. This isnotautomaticallywrongpreview orwrongactuatorassignment.

Rhasnetoutwardbelttransferintegral−1.701086Ns withshell+1.489384 despite smaller
departure. Componentsarenotcausalpercentages; forcesreacttobodymotion/slope/slip.
Clearanswer: motorcommandsdonotavoidallsidewayscomponents, evenwithpath-aligned
bodyreference. Earlyshaft/shelltargetsandlaterbeltactuationmustbothbeconsidered.
Priorupstreamreferencecausalresultretained; uniqueactuator/slopeforcecauseunproved.

[I98 signed command/force evidence](iterations/2026-11-29/sideways-command-audit/README.md).

## 43. I-99 and I-100: separate gap recovery from belt-feedback causation

The gap problem is not simply too little motor capacity. Native balance can
counter extra torque, as I-97 demonstrated. I-99 therefore keeps the original
G support-transfer posture maneuver but coordinates two balance consumers.
After G first shifts, a separate control normal follows the raw estimator
normal through a normalized first-order filter with time constant0.2s at5ms.
The desired attitude before G's offset and static holding feedforward use that
same normal. The observer, raw normal filter, support/load records, rolling
feedforward, gain schedule, vertical reference and incoming-drive preview
retain their original information and algorithms. This conditions the response
to an estimate; it does not improve the estimate or predict future terrain.

Fresh N133s, G45s and H133s Gazebo/DART recordings complete. N reproduces all79
original I-91 fields; G reproduces all79 original I-95 G fields. The common45s
view keeps later full-route peaks from relaxing prefix safety comparisons.
N/G/H stall is10.285/2.815/2.865s, local timed peak227.31/83.44/87.15mm and
acceleration peak2.214/5.655/3.478m/s². H is gentler than G after escape but
still fails the paired45s error, acceleration and angular-speed checks. I-99
prospectively allows absolute tilt15deg instead of the old paired tilt rule;
the complete old vector is still reported and its tilt failure remains.

On the full133s route, H passes all original I-91 moving/practical criteria.
Pathpeak228.55→146.19mm, timedpeak297.67→153.11mm and peak angular speed
4.243→1.671rad/s improve. PathRMS32.76→38.43mm, acceleration6.971→7.454m/s²
and total accumulated absolute world-z rotation12.61→21.81rad worsen. These
are different aspects of performance; a lower peak does not mean every metric
improves. Score attitude against both the used target and the raw current native
target at H's own state. Raw desired-up peak/RMS8.426/1.271deg versus used
4.082/.716deg expose the extra filter lag; both moving screens pass.

H fails final2s goal distance45.73mm, XY speed.25223m/s and total angular speed
1.57755rad/s. Native's final hold passes in this one case but native fails four
moving checks. Neither completes the entire acceptance screen. The user requires
full angular settling, not only yaw or a momentary near-goal position. No H
default promotion or across-phase robustness claim follows.

I-100 separately removes only the belt-B LQR contribution before preview/sync
during[20.590,21.000)s in the original straight−1 case. Feedforward, rolling
references, joint feedback, gains, inferred contacts, preview and caps remain
native; the raw−Ke field is retained with an explicit intervention delta.
All48 nonzero removals survive preparation, maximum.53596m/s. Event path peak
151.014→143.847mm and acceleration4.212→3.578m/s² improve modestly. Whole-route
acceleration4.613→4.762m/s² worsens later. At21s native belt feedback is already
zero, so there is no direct restoration step. Final rotation still fails.
This supports a real but modest feedback-branch contribution in that window,
not proof that belt force caused the entire departure or a deployable timegate.

[I99 full results and videos](iterations/2026-11-29/coordinated-gap-recovery/README.md),
[I100 belt-feedback counterfactual](iterations/2026-11-29/belt-feedback-transfer/README.md).

## 44. I-101 and I-102: an improved optimization objective can still lose

Before another physical trial, two independent saved-R/source audits test whether
mutating the reference cache or nominal integrated state explains R's later
jerk. It does not in this case: all9001 rows remain inferred touching with
fade1; rolling-shaft error overwrites its nominal angle and shell angle errors
are zero. Preview uses measured state. A proposed command-only rewrite is
algebraically equivalent, with at most1.19e−14 arithmetic differences. I-101
therefore records a rejected hypothesis and runs no physics. Do not present
floating-point-induced contact changes as a meaningful controller fix.

I-102 changes a genuinely different branch. Original R scales travel joint-rate
references through `u(a)=base+a*direction`, chooses a feasible fraction with20/s
recovery when available, and falls back to native `a=1` if no fraction satisfies
the current pre-sync box. M retains that feasible branch exactly but chooses
the infeasible fallback by minimizing `max_i |u_i(a)|/bound_i` on[0,1], choosing
the largest fraction on ties. Endpoints and intersections of ten signed affine
lines form a finite candidate set. An independent linear program validates it.
Native1 is included, so the instantaneous optimum cannot have a larger worst
normalized demand within roundoff. A result above1 is still infeasible; final
clipping remains necessary. This is not constrained-horizon LQR or a guarantee
about traction, actual velocity, balance or future state.

Saved R has19 infeasible rows,18 material scalar improvements; worst fallback
normalized peak15.019 becomes worst minimax2.229. New N/R/M physical45s runs
complete and reproduce all79 historical N/R fields. M has six infeasible rows
on its own changed trajectory. Its acceleration4.704m/s² fixes R's6.740m/s²
paired regression, but pathpeak142.805mm loses R's68.622mm benefit (N151.014mm).
M final XY48.064mm/s and total angular speed.34222rad/s also fail settling.
Two unchanged paired checks fail: path benefit and final angular speed.
The lower objective value is mathematically real but insufficient for the
application. M is rejected, with source and negative evidence retained.

First R/M command change is20.435s, state change20.440s. Later32s differences
compare closed-loop histories; do not claim a same-state late-jerk isolation.
No I-101 physical episode, no R/M combination with the belt mask, no parameter
sweep and no source/default adoption are hidden in these results.

[I101 negative scope audit](iterations/2026-11-29/reference-scope-audit/README.md),
[I102 minimum-violation study](iterations/2026-11-29/minimum-violation-reference/README.md).

## 45. I-103: returning to native balance alone worsens the finish

In sealed H goal data123–133s, G's additional posture offset is zero throughout,
but the.2s control-normal filter remains active. Raw/control separation reaches
2.211deg and holding-torque difference.05386N m. At123s separation is only
.001296deg while angular speed is already.4983rad/s. Persistent filtering is
therefore a testable later contributor, not an established initial-spin cause.

The approved J experiment composes exact H and changes only its goal/rest
normal policy. After first H activation, require planned speed<=.005m/s and
planned acceleration<=1e−12m/s² with G nonshift for.25s; ramp the.2s time
constant to zero with a.5s quintic, then return the exact raw normal and disable
the extra filter until explicit controller reset. Speed alone would qualify
114.320s during motion, so the acceleration condition matters. No heading
helper, rate target, gain, drive effort, contact estimator or cap changes.
A smooth time constant does not guarantee smooth total torque or stability.

One fresh full133s J reuses the just-sealed I-99 N/H comparisons, with exact
source binding and79-field prefix parity required before the first changed
command. Original I-91 used/raw target views, final2s and full angular criteria
remain unchanged. J has122–133s force diagnostics; H lacks that goal trace,
so paired goal-force attribution is unavailable. The earlier H paired prefix
failures remain by construction.

The physical comparison completes133s/26,601 states without falling. All79
fields equal H before first command123.255s; physical state/observer/preceding
input still match on that pre-actuation row, first state change123.260s.
The release123.25–123.75s occurs as declared, then1851 rows use the exact raw
normal. Final2s goalmax45.73→103.59mm, XY.25223→.36976m/s and full angular
speed1.57756→2.15875rad/s worsen. Both used/raw target screens still fail only
the two goal criteria. All earlier moving metrics remain exactly H. Reject J.
Independent886 scalars,174 booleans and six strict vectors agree, maximum
3.55e−15; recurrence/consumer/boundary checks pass. The negative result is a
valid experiment, not a setup failure or a basis for changing stopping limits.

[I103 declared goal-release study](iterations/2026-11-29/goal-balance-release/README.md).

## 46. I-104: goal braking helps rotation but does not settle

Before J's outcome, a conditional J+brake proposal is recorded. Saved H goal
geometry shows1951/1951 rows eligible for the existing unloaded-shell reaction
helper; direct yaw capacity.0926–.1498N m exceeds damping-only demand
.0209–.0850N m. This ignores net feedback cancellation/headroom/contact changes
and is not a stability prediction. H shell speeds reach5.98/5.45rad/s; torque
bounds alone do not govern reaction-wheel momentum or establish indefinite hold.

After J worsens stopping, amend the base prospectively to exact H+goal brake,
retaining H's control-normal filter. Keep J's failure and the earlier proposal
visible. After first H activation, planned low speed AND zero acceleration and
G nonshift for.25s latch current heading; a.5s quintic enters the helper with
fixed prior settings P.2,D.06, Perror cap.5rad, total shell torque cap.15N m,
horizontal reaction budget.05N m, lever.12 and inferred unloaded-shell<=5%.
No path-facing target, native initial-heading mutation, new observer, live
terrain truth, gain change or cap increase. Actual heading command is recorded
before native fade/clipping. This supplements LQR's existing rate feedback.

One K133s is planned, reusing sealed N/H/J and requiring all79 H fields before
the first helper effect and physical/observer/prior-input parity through that
pre-actuation row. Original H prefix failures remain. All12 I-91 performance
limits and both target views are unchanged. Original integrity `free_heading`
must be reported false on nonzero helper rows, with separate explicitly checked
goal-policy validity. There is no claim of identical free-heading-native
control or automatic adoption.

The first launch fails before workspace/plant creation because the copied parent
resolves its route under the wrong module-relative root. Counts and feature rows
are empty. Preserve that zero-physics attempt. A path-only correction and real
parent-preflight contract precede stage02, which completes K133s/26,601 states,
exit0 without falling. All79 H/K fields match before first helper123.255s;
physical/observer/preceding input still match on that row, first state123.260s.
This is one physical episode and two process attempts, not two trajectories.

K retains all ten moving/complete criteria but fails the two goal criteria.
Final2s total angular-speed RMS.914→.495rad/s and peak1.578→1.390 improve;
XY.25223→.29797m/s and goal45.73→47.82mm worsen. Final instantaneous angular
speed is about.584rad/s, so do not call it settled. Both target views agree.
Independent1174 scalars,244 booleans and eight vectors agree, maximum3.55e−15.
An initial verifier-only roundoff failure is preserved and corrected separately;
controller/data/performance thresholds do not change. All1592 full/goal frames
decode. No adoption or default change.

A preregistered pressure diagnostic finds12 sampled B-helper rows(.060s held
exposure) where B is inferred free but has positive actual last-solve pressure;
A's1950 helper rows have none. This is pre-command simulator pressure, not an
entire-hold loading guarantee or unique causal attribution. No sensor is added.

[I104 design and proposal amendment](iterations/2026-11-29/goal-heading-brake/README.md).

## 47. I-105: aligning the rotor objective restores goal settling in one case

A registered post-recording K command audit identifies a specific algebraic
conflict. Native shell-rate references remain zero, while the heading helper
requires unloaded shells to spin and exchange angular momentum with the platform.
At124s each measured shell rate is−5.9856rad/s. Its own LQR rate term is+.07624N m,
combined joint-rate block+.06807, all native LQR+.03538, helper−.03670 and actual
net−.001322 without clipping. The rate block opposes the helper on A1949/1949
and B1764/1806 evaluated free rows. These identities show opposing requested
torques; they do not prove that removing damping is safe or sufficient.

L composes exact K and changes only a private reference in the actual feedback
call. For a currently inferred-free eligible shell during the same goal ramp,
use `r_used=r_native+ramp*(measured_rate-r_native)`. At full ramp that rotor's
rate error is zero across all LQR command rows. Body attitude/rate/position
feedback remains; the stored gain bank is unchanged. Since the reference depends
on measured state, the effective feedback columns change. Do not claim unchanged
closed-loop gains or inherit the original Riccati stability argument.

Preserve outer raw rolling references, nominal state, preview inputs and held
reference history. Native feedback writes its held vref on touching rows, so L
restores only that entry to the raw reference after the private call; load/gain/
feedforward updates remain. On dropout the prior cache stays unchanged. Select
current measurement loads when touching, otherwise held loads. Raw/used/cache
references, actual error/−Ke and complete command stages are logged and checked.
The same-state raw−Ke counterfactual is pre-sync algebra, not a complete raw-K
physical or preparation forecast. There is no new torque component or amplitude.

One fresh L133s eight+0.9 uses exact simulated body/encoder state and inferred
contacts, original torque caps and.60m/s operating belts,5/1ms. The corrected
parent preflight is retained. Baseline N/H/J/K metrics may be reused only with
fixed artifact/source/window/threshold hashes; L alone is newly scored. All12
performance limits, both target views, final2s and full angular norm are unchanged.
Original free-heading integrity remains false with separate declared-policy
validation. All79 K/L fields must match before private-reference effect, with
physical/observer/previous input through the first applied row. Eighteen combined
contracts and the actual environment preflight pass before physical GO.

No shell-speed/momentum governor or stable handover is added. An eligibility
change can reinstate rate tracking abruptly; finite reaction momentum and
contact identity uncertainty remain. This is the final planned physical trial
in the current investigation, not a new estimator or a globally adopted controller.

The physical L133s/26,601-state recording completes without falling. All79 K/L
fields match before private-reference/command effect123.255s; physical state,
observer and prior input match on that pre-actuation row, first state123.260s.
Declared goal/reaction policy is valid. Original native-only free-heading
integrity is truthfully false, with that `INVALID_EVIDENCE` classification kept
separate. All12 unchanged application-performance checks pass in used and raw
current native target views. This is a valid declared-policy case pass; do not
rename it an unchanged native free-heading experiment.

Position/speed/balance remain in the goal band from123s. Full platform rotation
also enters its band at125.09s,2.09s after planned stop. The required2s dwell is
confirmed127.09s with no later exit through133s. Final2s maximum goal error is
.0487mm, XY speed.0358mm/s and platform3D angular speed.000872rad/s(.050deg/s).
Final sample goal error.0114mm. These are ideal-state simulation results, not
real robot accuracy. Final absolute tilt7.557deg tracks the terrain-relative
target; its desired-up error is.000350deg. Balanced does not mean world-vertical.

Independent1454 scalar and302 boolean comparisons plus ten gate vectors agree,
maximum3.55e−15. Old N/H/J/K scores are reused after exact bindings; L alone is
newly reduced. A verifier-only missing-serialized-flag assumption is preserved
and corrected; direct numerical scope/gates/controller/tolerances are unchanged.
The final report is independent completed_stage02. All1592 full/goal video
frames decode; encoded-frame review checks state, actual references, clock and
133s unheld. New explicit plaintext source copies and exact source archive are
preserved for review/restoration.

The K/L controlled comparison supports the inconsistent free-rotor objective
as a contributor to the stopping regression. It does not solve all motion
deviation. G/H already provided pathpeak228.55→146.19mm and gap pause10.285→
2.865s. L inherits that entire moving trace; moving RMS32.76→38.43mm and whole
acceleration6.971→7.454m/s² are worse than N within original thresholds. Original
H paired0–45s failures remain failed, despite the later full application pass.

The original actuator-feasibility concern remains serious. At73.655s, held
shaft/shell-A references−826.309/+2976.011rad/s produce requests−188.947/
+238.200N m, delivered only−1.5/+.6N m by clipping. These peaks and.610s
clipped exposure occur before L's goal intervention, identically H/K/L.
The goal123–133s has zero clipping, acceleration peak.02289m/s² and speed
.009485m/s. Earlier whole-run acceleration/speed/tilt peaks at66.92/73.915/
101.555s are not new goal-recovery costs. Application success does not establish
hard constrained optimization, feasible raw references or global stability.

Unloaded A keeps reaction momentum: goal A/B rate magnitudes peak14.664/7.339
rad/s and end−14.509/−.180rad/s while terminal platform norm is.0002266rad/s.
The pressure diagnostic finds no sampled positive-normal-pressure mismatch in
1950 helper rows per shell, with the same last-solve/whole-hold limitations as
K. No speed/momentum governor, generic support transition or indefinite hold
has been validated. The original straight departure and other initial phases
remain untested by this new policy. Keep N defaults unchanged; retain L as a
promising one-case candidate, with further matched feasibility/phase validation
required before broader adoption. No further physics follows in this batch.

[I105 design and exact information boundary](iterations/2026-11-29/goal-reaction-consistency/README.md).

## 48. I-106: higher gap-entry momentum has not been tested

This is a new reduction of existing native N, I94 release R94, I95 posture G95,
I97 extra-torque E97 and I99 coordinated-normal H99 records. Zero new physical
episodes or controller changes. Route eight, initial shaft+0.9rad, initial
yaw158deg, same terrain,5ms control/1ms physics, torque caps1.5/.6/.6N m and
belt speed caps.6/.6m/s. The five planned XY paths and velocity arrays are
exactly equal over the common interval. Their actual20–27.9s approach speed
statistics also agree. These are policy comparisons, not faster-entry trials.

At27.900s native XY speed34.993mm/s exceeds desired24.500mm/s. At28.115s it
has fallen to.785mm/s while desired remains24.578mm/s. This coincides with
two-rim contact and the normal-hold transition; initial impact/friction/control
effects are not separated. Prior I94 ablation supports the hold's contribution
to prolonging the stall, not the claim that it alone caused the initial arrest.

At35.4s desired21.478mm/s contrasts with actual.000120mm/s. New torques are
[.03132,.05824,.21902]N m, using[2.09,9.71,36.50]%of the caps; native45s has
no clipping. Both rims are correctly inferred and loaded, and belts are zero.
Shaft/shell rates are LQR state references, not direct speed-servo commands.
Balance, position, velocity and holding contributions combine into torque;
large rate error does not force that torque to reach its bound. Torque headroom
alone does not establish usable travel authority under the contact constraints.

I97's extra shaft torque starts after the stall. At29s extra+.11837N m meets
native pre-sync command difference−.12506N m (LQR−.125034N m), leaving net
applied difference−.00669N m.
Its stall changes10.285→10.205s. Earlier R94/G95/H99 policies shorten that
pause at the same approach reference and caps, with their old regressions
retained. The audit neither rejects more entry momentum nor proves it safe.
A coherent faster-entry trial must measure actual speed at the same spatial
entry, successful exit, tilt, acceleration and subsequent recovery. Merely
raising an inactive torque cap or adding another post-stall pulse does not
test that hypothesis. This next physical comparison is proposed only.

[Facts, numeric report, plot/PDF, exact source and reproduction](iterations/2026-11-29/gap-speed-hypothesis/README.md).

## 49. I-107: abrupt belt commands and outward belt action are real

This saved-data audit reuses straight−1rad native N, reference guard R,
B-LQR-only diagnostic Z and minimum-violation M. Yaw113deg, original moderate
terrain route, same5ms/1ms clocks and1.5/.6/.6N m,.6/.6m/s caps. No physics,
controller, observer, gain or preview replay. Static kinematic model queries
transform recorded inputs and contact normals; truth is evaluation-only.

In native N at20.605s the inferred support changes from shell B to belt B,
while the last actual solve is still shell B. Belt speed goes.002091→.255615m/s,
of which.234830 is LQR and.020784 rolling feedforward. At20.606s the next1ms
solve first records actual belt-B force and normal load above5%weight. The
first5ms sampled control row above that pressure threshold is20.615s; these
different sampling clocks explain the earlier20.615 wording. At20.615s the
inference is shell B despite actual belt loading, and the new belt speed drops
to zero. Actual and inferred surfaces subsequently switch repeatedly. This
does not isolate constant computation delay as the cause.

At20.925s belt B jumps0→.560488m/s in5ms with actual/inferred belt loads
18.120/18.357N. Its components are LQR.546193 plus rolling feedforward.014295;
preview blend and transition delta are zero. The LQR's body/position block is
.541261 and measured-joint-rate block+.004932m/s. At21s belt B changes
.578787→0 as actual/inferred support is shell B. These large steps primarily
reflect support-dependent LQR output appearing/disappearing, not a preview
blend discontinuity. Native least-squares allocation does not instantiate the
bounded allocator; its nominal rolling_acceleration_limits do not bound the
total post-LQR belt input. Final clipping enforces speed magnitude only.
The simulated belt prescribes contact surface speed without rotor inertia or
a motor acceleration model. Input difference divided by5ms is commanded
surface-speed slew, **not measured robot acceleration**.

Positive belt material velocity follows tangential carrier Y. Its belt-only
equivalent pure-translation root contribution has the opposite sign; complete
no-slip root motion also includes body rotation and joint motion. Viewing
texture travel alone reverses the belt contribution's interpretation.
At20.925s belt B's equivalent root cross component is
−.54576m/s, toward the observed departure side. Actual recorded belt force also
acts outward during parts of the loaded transfer. Both normal and tangential
force parts matter; retain zero-normal/nonzero-tangential records. Command
kinematics are no-slip predictions, not actual robot velocity or motor force.
Sampled force integrals are not exact solver impulses or causal percentages.

Recorded state precedes the new command. At21s the already observed cross
speed−.25344m/s cannot be attributed to the zero command newly emitted then;
the preceding held belt speed was+.57879m/s. At20.8s the last solve has no
belt force, but that frame cannot exonerate loaded belt action earlier/later.
The earlier20.430–20.590 joint-reference event precedes actual belt force;
this chronology does not by itself identify the physical cause of the main
lateral burst.

I100's controlled brief removal of only B-LQR reduces departure151.014→
143.847mm. That is evidence for that branch's contribution under that window,
not an all-belt causal test. Total final B speed suppression over the full
departure window would be a cleaner next diagnostic before designing smoothing.
Zero speed still permits friction/braking; it is not force-free contact. All
actual overrides must reach the plant/mirror/observer consistently, and release
transients must be evaluated separately. A naive rate cap can keep an outdated
speed through a contact switch and delay necessary balance corrections.
Neither this counterfactual nor a new smoothing controller was run here.

**Handoff clarification:**5ms is the update interval, not preparation lead
time. The existing120ms geometric preview already commands an unloaded belt
earlier; recorded preparation is active at20.000/20.100/20.400s before first
raw loading20.606s. Repeated local previews are not a600ms prediction. The
20.925 jump is a later support switch. Its.546193m/s LQR correction is distinct
from shell-radius speed conversion and the.014295m/s rolling feedforward.
Current matching cancels predicted incoming point velocity along the belt
axis; outgoing contact velocity is diagnostic only. Preparation eligibility
depends on geometry/gap and drops to zero by5%inferred load, leaving loaded
feedback without a continuity requirement. Earlier coherent matching plus
continuous balance takeover is a plausible design question, not an implemented
fix. [Plain explanation and source](iterations/2026-11-29/belt-speed-transition-audit/reading_stage02/HANDOFF_EXPLANATION.md).

[Chronology, plots/PDFs, reports, exact source and reproduction](iterations/2026-11-29/belt-speed-transition-audit/README.md).

## 50. I-108: smooth takeover improves commands more than path departure

The user authorizes implementing the preceding matching/handoff idea. This
completed experiment uses the original straight−1rad/yaw113deg moderate route,
same Gazebo Harmonic/DART plant,5ms/1ms clocks, torque limits1.5/.6/.6N m and
belt limits.6/.6m/s. Both fresh N/S recordings complete45s/9001rows, observed
exit0 without a reported physical failure. This is separate from the I105
figure-eight+0.9 candidate and does not include its gap/goal-heading features.

S is a result-owned post-command adapter protecting only belt B. Before20s
it returns native output exactly. After rounded index4000 it continues through
the end, with no24s hard restoration. The clock enable isolates the known
event; it is not a general deployable trigger. The live LQR computes its raw
demand unchanged, and all gains, errors, references, contact/observer/normal
updates and existing120ms preview remain native. Online data are simulated
body/joint state and inferred contacts; no solver truth or terrain map is used.

Reuse the existing belt preview matching target `m` when preview blend>0 or
inferred belt-B load fraction>=.05; otherwise use zero. Let alpha target be
`clip(load_fraction/.05,0,1)`. Start alpha0 at enable and move toward its target
by at most `dt/.120` per update without resetting on support switches. Desired
speed is `(1-alpha)*m + alpha*native_applied_B`. Clip final speed to the
intersection of the amplitude box and the actual previous applied B±.015m/s.
The3m/s² and120ms settings are numerical assumptions, not measured motors.
Missing/degenerate geometry falls back to native desired speed while the slew
limit stays active; no such fallback occurs in this trial. Invalid data fail.

Keep raw native requested/applied/clipping in the sidecar and record a separate
post-native delta. The actual used B reaches the plant, mirror and next observer
interval. Other channels are unchanged at the same state; their native commands
naturally diverge after physical states differ. This changes closed-loop control
and has no inherited global LQR stability guarantee. Scalar slew does not bound
contact forces, body acceleration or changes in world-frame drive direction.

N matches all79 original I91 fields. N/S all79 match4000pre20s rows, and the
physical state/observer/prior input match through20s. First input change20.000s;
first recorded q/v difference20.610s. At20.605 raw native B.255615m/s is
replaced by.017091m/s from preceding.002091, using matching.008172 and
alpha.04167. The command continuity implementation works as specified.

Maximum held B step20–45s falls.578787→.015000m/s. Event path peak changes
151.014→146.930mm, only4.084mm. Event50ms acceleration4.212→3.622m/s² and
whole4.613→4.541 improve; whole tilt8.38890deg and angular peak1.480095rad/s
are unchanged. Final2s XY maximum46.562→2.350mm/s improves, but goal distance
10.619→18.005mm worsens. The latter remains below the absolute20mm threshold
but fails the prospectively fixed paired non-worsening check. No threshold
is changed after outcomes.

S passes11/12 original application performance checks, versus native9/12;
it passes path and final position/speed/balance but still fails full rotation.
Final angular norm maximum.296092→.114371rad/s remains above.05. Final
absolute world-Z spin.047639→.113657rad/s worsens. Total angular norm is not
yaw rate, and maximum over43–45s is not the single terminal value. Do not
claim improved yaw settling from the total-norm result. Neither case satisfies
the user's complete stop requirement.

Native feedback-input routing and separately declared policy validity pass;
original native-output identity is trueN/falseS, with original native-only
INVALID_EVIDENCE retained for S. Own used target equals raw-current-native
target because references are unchanged. Saved-N attitude errors are descriptive
at matching clocks, not a separately applied reference or a duplicate exported
strict vector. Independent510report comparisons agree, max4.44e−16; each
capture verifies4000actual1ms solves/800holds. Ten feature, seven runner and
four independent arithmetic contracts are scoped checks; repeated earlier
stages overlap. Full451/event81 frames decode under prospectively fixed windows.

Decision: do not replace the baseline with this setting. Preserve the smoother
output and the mixed/negative trajectory result. It does not rule out belt
influence: loaded feedback remains and joint/contact histories change after
divergence. Matching, load blend and slew changed together; their individual
effects are not isolated. The upstream joint-reference burst remains native.
No tuning sweep, total-belt blackout, higher gap-entry speed trial, broader
trajectory validation, default promotion or additional physical retry ran.

[Completed study, videos, source and reading report](iterations/2026-11-29/belt-handoff-continuity/README.md).


## 51. I-109: simple terrain separates modest drift from the rough-map failure

The user asks for flat ground and flat→ramp/bank→flat straight tests to make
terrain and handover behavior easier to diagnose. Six fixed fresh Gazebo
Harmonic/DART episodes compare native N with S0, the exact I108 B-only policy
except enable index0 instead of4000. This is a new study setting, not a rewrite
of I108. Core LQR, gain bank, momentum observer, inferred-contact feedforward,
120ms geometric preview and operating torque/speed caps remain unchanged.
S0 combines existing measured-state matching,120ms load blending and a3m/s²
final speed slew bound. It does not add a sensor, map or dynamic forecast.

All three maps use the same10mm physical collision mesh, friction.70 and
bounds. Flat is level. The longitudinal slope rises smoothly0→6deg over
x=.25–.45m, stays6deg through.75m, then returns to zero by.95m; its final
flat plateau is52.552mm higher. The bank has h=y*tan6deg*window(x), with
level centerline and0→6→0deg transverse slope. Six degrees is not its maximum
resultant slope off-center. Static corridor curvature/facet differences and
out-of-corridor limits are retained; analytic mirror geometry is not exact
physical mesh facets. The visible top uses the actual physical terrain mesh.

Common reference[0,0]→[1.2,0]m, cruise.06m/s, start1s, speed ramps1.5s,
stop22.5s and10s goal hold. Initial shaft−1rad, platform yaw0, free heading.
The physical robot's existing equatorial seam remains. Body/joint state is
exact simulated measurement; online contact is still observer-inferred.
Contact-free StateMirror has no terrain/solver-contact access. Solver truth
is for setup, physical simulation and evaluation. No real-robot evidence exists.

All six full32.5s recordings complete, traverse their section and preserve
same-map initial physical/observer/prior-input identity. Each captures32500
actual1ms solves/6500held commands with no failed holds; setup ground presses
are separate. All132sources/34inputs stay unchanged. There are no retries,
extra physical arms or after-outcome tuning. Native output identity is trueN,
falseS0, with S0's separately declared policy validity and input ledger passing.
All raw native commands/refs/gains/observer states remain available for audit.

The same12 original I91 absolute application thresholds are retained with the
new reference clock/endpoint. Final2s is fixed30.5–32.5s. Native passes12/12
on all maps; S0 passes flat/bank, but ramp11/12 misses full rotation:
.050770rad/s>.05. Its world-Z maximum is only.009123rad/s, so this is not a
yaw-spin failure. Native final goal-window maxima1.387/1.202/.311mm are distinct
from terminal samples. Native sideways peaks7.046/6.001/28.913mm are distinct
from timed43.540/31.850/28.939mm peaks, which include along-path error. No
clipping occurs in any case. Physical completion alone is not acceptance.

The bank's29mm lateral transient peaks8.720s with shell-A/rim actual and
inferred support, and zero previous/current belt commands. Flat/ramp timed
peaks have shell-B/rim support. All three timed peaks occur before the first
modified B input and first observed physical N/S0 differences at12.735/
12.495/13.105s. The B-only intervention cannot correct those already completed
shared peaks; this does not identify the whole terrain/shell/belt cause or
refute smoothing belt A. Native B steps are only.005223/.005731/.011746m/s,
all below.015. Thus these gentle fixtures do not exercise the slew cap or
validate suppressing the old.579m/s burst. Matching/blending still changes
later input history. There is no evidence here to replace native with S0.

A later descriptive audit registers its definition before reading its arrays:
after wheel-center x=.95, first2s dwell with path distance<=20mm, velocity
residual<=20mm/s, native up error<=2deg and tilt<=15deg. Ramp N enters.800s
after the station, S01.040s; bank N.045s, bankS0/flat already qualify at their
station. Dwell confirms2s later; no later exits are observed through32.5s.
This motion band excludes full rotation and timed-position catch-up. Center
crossing is not last slope contact/impact, and already-in-band does not mean
zero physical reaction latency. Original acceptance gates stay unchanged.

Independent reduction agrees on5025report fields, max2.84e−14. A latent frozen
verifier helper NameError was found before scoring; preserve its original
source and use a separately registered binding-only wrapper with inherited
helper. One synthetic full-policy contract reproduces/corrects that binding;
it is not a physical test. Original four arithmetic contracts, eight fixture/
feature and eight runner contracts remain separately scoped. A failed video
geometry check passed Path instead of str to MuJoCo; a later display-only
wrapper corrects it without changing controller, recordings, metrics or gates.
Earlier failed/static/development stages remain visible. Three full326-frame
videos decode; source figure previews support the four-page findings PDF.

Keep native. These same-phase/yaw/speed, gentle-map passes establish a useful
controlled baseline; they do not fix the old rough-Mars gap/departure or verify
other initial configurations, abrupt slopes or faster gap entry. Old and new
routes also change yaw/path/speed history, so this is not a clean terrain-only
ablation of the Mars failure. Preserve negative I108 and earlier evidence.

[Completed design, three videos, reports and source](iterations/2026-11-29/simple-terrain-handoff/README.md).


## 52. I-110: bank entry, early belt feedback and balance reorientation

The user correctly points out that the simple bank reproduces visible
terrain-transition departure despite passing the application thresholds. They
ask whether perception/algorithms could prevent it, then remind us that four
cameras and mapped lean were already tried. Keep I84/I85 and later rate/filter
regressions visible. The user authorizes the best next action; choose saved-data
diagnosis before another sensor/controller addition.

Reuse only the three I109 native flat/ramp/bank32.5s recordings at phase−1rad,
yaw0/free heading, straight+x1.2m/.06m/s, same LQR/observer/FF/120ms preview and
.6m/s belt caps. No new physical episodes, source/default/gain changes or new
acceptance gate. Full0–32.5 and focus5–13s fixed before own reductions, with
old I109 outcomes known: this is posthoc diagnosis, not a blind experiment.
All inputs and source/dependencies are hash-bound. Primary analytic whole-COM
kinematics are independently checked against MuJoCo recorded-state kinematics;
neither integrates dynamics. Both close signed contact+gravity+disturbance
against whole-COM momentum change. Root velocity alone is not COM velocity.

**Early belt action is verified.** At7s, new beltA speed+.023359m/s has surface
Y column+.999885, corresponding to rootY−.023356m/s for pure translation/no
slip. The prior A command is+.024485m/s. The planned rolling-only A reference
is−.0000277m/s, belt preparation weight0 and belt holdingFF0: LQRfeedback supplies
almost all the request. Inferred A load18.247N is separate from preceding
(6.995,7] physical mean A pressure18.248N. The7s state precedes the new input;
force/velocity projection is not a physical causal share. Body rotation/slip
also affect actual motion. At8.72s peak, both belts are zero and shellA is
correctly identified. That peak cannot exclude earlier loaded-belt action.

At7s beltA feedback components include position+.005221, attitude+.007144,
linear velocity+.047183, angular velocity−.036256 and joint velocity+.000095m/s.
They are coupled balance/travel feedback, not independent physical forces.
Their presence does not prove a sign bug or that removing them preserves balance.
At8.72s shellA holdingFF+.175434N m versus total+.183828N m coexists with
opposing position/attitude/rate terms; torque must not be treated as belt speed
or pushed through a velocity Jacobian to assign physical acceleration.

**The force observer performs well here.** Bankfocus intervalforce difference
RMS.000123671N. Intrinsic normals from equivalently filtered physical versus
observer wrenches differ.002350deg RMS. The controller normal differs from the
5ms pressure-weighted facet normal by.591661deg RMS/max2.741447deg; those are
different observables, not a direct computation-delay measure. Normal recurrence,
static holding output, rolling references and inferred loads reconstruct exactly
from the saved state/filter seed. Full command and state-block ledgers pass;
no total input clipping. Properly matched force/normal comparisons do not
support blaming this excursion on a large momentum-force estimation error.

Bank descriptive50ms-dwell0.5deg cross-angle entries: facet6.735s, observer
intrinsic6.780, controller/desiredlean6.795, actuallean6.835. Lateral speed
10mm/s entry6.790, departure2mm6.820/5mm7.080/10mm7.360. These are threshold
offsets, not measured impact or computation latency. The first bank excursion
and a later10.1–10.8s shell/rim oscillation are separate. Flat/ramp also show
intrinsic-equivalent normal changes on rims while physical facets differ.

**Both translation and reorientation are visible.** At8.72s desired cross lean
5.681deg, actual5.880deg, fullup error.203deg; focusup tracking RMS.3049deg.
The target is intentionally different from terrain normal: desiredlean is
approximately−lean_factor*normalXY plus requested acceleration/gravity. Their
9–15deg angular separation is not an estimation or tracking error.
Relative to5s: rootYshift−28.8825mm = COM−16.1876mm +root-relative−12.6948mm.
Absolute path departure is28.9128mm. This is an exact signed kinematic identity,
not percentages of error caused by motor/terrain. At the later negative-vY
peak10.65s, root−43.414mm/s = COM−8.075 +relative−35.339mm/s, showing why wheel
center acceleration alone mischaracterizes whole-robot force response.

Bank5ms all/admitted force closure RMS.000161572N,max.002505819N. Dropping
zero-normal tangential rows via the native pressure mask raises RMS.12750N.
Pressure classification and complete force accounting serve different roles.
Sixty selected cross-method quantity comparisons pass (20permap, not60tests).
Four primary-physics, six control and four independent arithmetic/frame contracts
have separate scopes; no full repo suite claim. Endpoint-inclusive state and
completed-hold normal summaries differ slightly; same-mask comparisons agree.

Keep native LQR, momentumobserver and FF/preview, cameras parked. The evidence
supports investigating coupled balance and travel response rather than changing
the observer family. One specific future hypothesis: desired lean changes while
body angular-rate references remain zero and rolling allocation assumes zero
reference body rotation. A future coordinated posture/rate/rolling reference
trial could address that mismatch. It is not implemented or established as the
cause of all29mm; I87/I88's rate-only regressions remain relevant. The need for
balance motion and safe actuator limits cannot be bypassed by suppressing the
loaded belt without a separately declared physical test.

Preserve physicsstage01 registration seal-self-lookup setup error and corrected
stage02, plus publicationstage01 variable-shadowing error and correctedstage02.
No failed stage runs new physics. Four-page PDF and aligned plot are checked
through source PNGs/PDF structure; no rasterized-PDF visual check is claimed.
Original I109 data/bundles remain unchanged, with new audit evidence separately
archived and original dense inputs bound to their existing archive.

[Findings PDF, timeline, source and reproduction](iterations/2026-11-29/bank-entry-diagnosis/README.md).

## 53. I-111: ideal preview through coordinated references — completed negative result

Following I110, the user suggested four surrounding depth cameras and terrain
memory to prepare for a bank before reaching it. Rather than add perception
first, test one control interface with ideal known geometry. Exactly three
serial Gazebo Harmonic/DART recordings use I109's immutable 10 mm bank mesh,
same 1.2 m +x route at 0.06 m/s, phase −1 rad, yaw 0/free heading, 5 ms control,
1 ms physics, 0.6 m/s operating belt caps and original gains/observer. Each
finishes 32.5 s, including a 10 s goal hold. No retries or outcome tuning.

N is native and reproduces all 50 I109 bank arrays byte exactly. C shapes the
whole observer-derived native desired tilt with the existing two-stage filter
(tau 0.08 s, rate limit 15 deg/s, activation 0, tilt disk 28 deg), then supplies
its angular-rate reference to both LQR velocity feedback and rolling contact
kinematics. C therefore combines shaping, approximately 0.16 s cascade lag,
and coordination; it is not an isolated test of coordination alone.

P adds ideal-map future-minus-current terrain-only tilt contrast along the
nominal reference at t+0.5 s versus t, bounded to 2 deg before the same shaper.
It preserves the current equivalent-contact/rim contribution. Current inferred
support still supplies gain routing, holding compensation and vertical motion;
future slope is not used as current holding torque. No camera/SLAM, future
actual robot state, contact load or physical contact truth enters control.
The analytic map differs slightly from triangulated physical facets. C/P
histories match in all 49 compared precision arrays for 1,084 rows before
nonzero preview contrast at 5.420 s (the differing no-map flag is excluded),
including physical/observer/prior-input state at activation.

Desired-up angular motion excludes carried actual yaw derivative and is
expressed in the actual body frame. With current inferred contact Jacobians,
the reference allocation includes body rotation:
`M_drive * drive_ref = -v_ref_xy - J_rotation * omega_ref_body`.
Use native drive preferences and conditional bounded least squares only if
unconstrained joint 20 rad/s or belt 0.6 m/s reference limits would be exceeded.
These are assumed study limits. This is kinematic reference coordination,
not constrained LQR, dynamic trajectory optimization or a motor torque-speed
model. In fact no fallback, active bound, solver failure or clipping occurs.
C/P still have 226/95 nonzero rolling residual rows (>1e-8 across 6,501 rows).
These are compatibility residuals, not measured slip or physical causal shares;
N's zero residual field is a no-new-allocator sentinel.

| Metric | N | C | P |
|---|---:|---:|---:|
| Whole and moving lateral peak (mm) | 28.913 | 43.204 | 68.303 |
| Moving geometric RMS (mm) | 11.242 | 17.496 | 28.262 |
| Moving timed RMS (mm) | 13.779 | 23.180 | 29.454 |
| Whole 50 ms acceleration peak (m/s²) | 1.902 | 1.744 | 1.124 |
| Whole absolute tilt peak (deg) | 7.145 | 8.207 | 5.980 |
| Whole full angular-speed peak (rad/s) | 0.44610 | 0.42766 | 0.31388 |
| Final 2 s maximum goal distance (mm) | 0.311 | 1.584 | 0.988 |
| Final 2 s maximum full angular speed (rad/s) | 0.006817 | 0.021073 | 0.011377 |

All pass the original 12 absolute checks, including path/balance/arrival and
full-platform rotation settling, in both USED-target and same-state raw-native
target views. The latter means native target at each candidate's own state and
history, not another physical rollout. Nevertheless P's lateral peak is 136.2%
worse than N and 58.1% worse than C, failing the predeclared 20%/10% reductions.
Both candidates fail relative tracking-RMS guards; C also fails relative tilt
and final-angular guards. Those relative failures do not mean absolute settling
failed. P reduces some motion peaks while worsening tracking; do not adopt it.

Pre-entry nominal-window peaks are only 1.124/1.558/1.558 mm, and whole-window
scoring counts preparation motion. The nominal 5.916667 s marker is not actual
contact onset. Descriptive held-start exposure can extend to 5.920 s; it is not
a delay estimate. Independent policy/frame/Jacobian/LS/map checks pass; 3,327
metric comparisons agree within 2.84e-14. A later post-summary shaper/clock
integrity supplement passes without changing performance gates. Actual used
inputs are verified through plant, mirror and next observer interval.

Feature 8, runner 14 and independent analytic 3 focused contracts passed in
separate scopes; earlier repeats overlap. Static 476 scalar/model/Jacobian
checks are not 476 tests. Setup errors and their prephysics corrections remain
visible. No full-repository suite claim. Videos contain the full run at 2x and
fixed 5–13 s at 1x, with matched clocks and actual terrain mesh. Four PDF source
PNGs were visually reviewed; PDF structure, not rasterized PDF, was checked.

Keep native LQR/momentum observer/inferred-contact feedforward and the existing
120 ms local-plane drive preparation. Park cameras for the final baseline.
This rejects one fixed method on one bank/configuration, not terrain mapping
generally. It does not establish a unique cause or prove native's 29 mm
excursion unavoidable. Better dynamically planned posture and travel remain a
future possibility; no additional tuning or physical run is claimed here.

[Fixed design, reports, full/entry videos, PDF and reproduction](iterations/2026-11-29/coordinated-terrain-preview/README.md).

## 54. I-112: current-plane planning model fails on flat and bank recordings

The user approves the immediate model check before any new dynamic reference
planner. Reuse I109 native flat_N/bank_N only: phase −1 rad, yaw 0/free heading,
straight +x 1.2 m route at 0.06 m/s, 0.6 m/s operating belt caps and unchanged
LQR/momentum observer/feedforward. The recorded plant is Gazebo Harmonic/DART.
New computations use the unchanged EstimatedPlanePredictor in private MuJoCo
3.16.0. No new Gazebo episode, live controller, observer update, gain redesign,
camera pipeline or planner is run.

Every 5 ms start from 5.000 through 19.000 s gets a 5 ms prediction (2,801 per
map); every tenth start gets a 0.5 s prediction (281 per map). Initialize only
with that start's measured simulated q/v, inferred contact point/normal/load,
friction and previous applied command for scalar plane-offset calibration
(existing ±3 mm, 20 iterations). Replay each actual recorded 5 ms command;
future command values are retrospectively known test inputs, not an online
forecast. No future measured state, normal, load or physical contact corrects
the trajectory. The fitted plane stays fixed. Existing transition calls reset
their own integration/warmstart at their own predicted q/v every 5 ms; this API
behavior is preserved, not changed to continuous integration warmstart.

A long forecast shares its first node with its short counterpart. There are
5,602 calibrations, 61,240 unique 5 ms model holds and 306,200 private 1 ms
steps, with all starts/nodes/inputs complete and no exclusions. Shared prefixes
are byte exact. Every forecast call completes; completion is not adequacy.
All bound 83 sources/429 inputs remain unchanged, as do old campaign files.

Before forecasts, retain I90's dynamic error limits: RMS error no more than
max(floor, 20% of actual increment RMS), peak no more than max(floor, 35% of
actual increment peak), and at least 20% RMS improvement over constant current
velocity/rate when the actual increments are informative. At 5 ms use linear
floors 0.2/1 mm/s, angular 0.002/0.010 rad/s, up limits 0.01/0.05 deg. At 0.5 s
use 2/10 mm/s, 0.020/0.100 rad/s and 0.5/2 deg. These are fixed study adequacy
assumptions. Accuracy/integrity failure takes precedence; otherwise insufficient
excitation yields INCONCLUSIVE, with improvement not applicable. All groups
are informative here, so this qualification does not determine the result.

| Case / horizon | Root velocity RMS error (mm/s) | Allowed (mm/s) | COM velocity RMS error (mm/s) | Angular RMS error (rad/s) | Up RMS error (deg) |
|---|---:|---:|---:|---:|---:|
| Flat / 5 ms | 2.004 | 0.434 | 1.111 | 0.008460 | 0.001462 |
| Bank / 5 ms | 1.975 | 0.521 | 1.233 | 0.008217 | 0.001460 |
| Flat / 0.5 s | 161.813 | 5.662 | 188.069 | 2.001292 | 16.556 |
| Bank / 0.5 s | 214.737 | 5.219 | 150.769 | 2.070056 | 16.675 |

All four conditions FAIL dynamic accuracy, with every input/frame/current-plane/
model-integrity check passing. Root/COM velocities and angular velocities are
world-vector norms, not lateral departure distances. Short up errors pass,
but short position/attitude agreement does not validate predicted increments.
Long constant-current-velocity root error RMS is only 28.310/26.094 mm/s,
making the nonlinear forecast about 5.72/8.23 times worse (flat/bank). Long
lateral position error RMS is 13.659/28.415 mm, peak 105.640/130.345 mm; those
are descriptive and cannot rescue failure. Worst interiors over all 100 nodes
remain reported. Initial load fitting brackets at every start and meets its
existing tolerance at 2,769/2,801 flat and 2,726/2,801 bank starts; misses stay
scored. Matching one scalar load is insufficient to validate future dynamics.

Independent analytical COM versus MuJoCo subtree kinematics agrees on 7,365
selected scalars and 92 shared arrays, max discrepancy 2.84e-14. Named robot
masses/inertias/frames/joint axes/q-v indices match between controller and
Gazebo XML despite different numeric terrain-body IDs. Final producer 9,
primary 3 and independent 8 focused contracts have separate scopes; earlier
overlapping executions are not added or called a full repository suite.
Preserve the producer count correction, seal-relative-path preflight failure
and correction, and publication relative-path CLI failure. Final PDF stage03
is a later explanation-only wrapper over frozen successful stage02; no model,
recording, criterion or metric is changed. Source PNG pages and PDF structure
are checked separately from rasterized PDF review.

**Decision:** stop planning or gain redesign under this model and keep native.
This private predictor is absent from native LQR's existing 120 ms geometric
drive preview and I111 C/P, so its failure does not itself cause or explain
their deviations. It identifies a barrier to a proposed next approach. Current
wrench estimation from measured motion and forward prediction of contact/motion
are distinct; the I110 observer result remains valid. Flat-ground failure
shows changing terrain is not required, but does not uniquely identify plane
representation, calibration, contact solver differences, warmstart semantics
or other assumptions as the cause. The bank's future geometry was not supplied;
no ideal-map forward model was tested. Altered-input response and stability
would remain unvalidated even after a successful nominal replay.

[Fixed design, four-page findings, closed reports and reproduction](iterations/2026-11-29/bank-model-validation/README.md).

## 55. I-113: native baseline demonstrations on flat, bank and Mars terrain

The user requests more presentation footage and trajectories, retaining the
best native baseline. This is a new demonstration campaign, with no controller,
observer, gain, contact-prediction or heading-policy changes. Use native LQR,
momentum observer, inferred-contact feedforward and the existing 120 ms
current-local-plane geometric incoming-drive preparation. That preview is not
the separate dynamics predictor rejected in I112. No camera, elevation-map
planner, MPC, particle filter, learned contact estimator or hardware is added.

Nine serial Gazebo Harmonic/DART episodes combine straight, S and figure-eight
paths with flat ground, I109's transverse bank and the actual MarsYard2021 DEM.
All use shaft phase −1 rad, original gain-design/template belt limits 0.3 m/s
and selected live operating limits 0.6 m/s. Flat/bank use local origin [0,0]
and yaw/route rotation 0 deg; Mars uses fixed site [−2.4,10] and yaw/rotation
113 deg. Heading remains free. Same local shapes and clock do not make the
world initial state identical; this is not a terrain-only causal experiment
or a multi-phase robustness claim. Recorded state is simulated, not hardware.

Straight preserves I109's 1.2 m reference at 0.06 m/s, with total32.5s. S uses
[1.2u, 0.12 sin(2πu)] over45s, total56s. Eight uses
[0.6(1−cos(2πu)), 0.12 sin(4πu)] over128s, total139s. S/eight use analytic
quintic progress u=10r³−15r⁴+6r⁵, r=(t−1)/duration, clipped at endpoints.
Every case includes initial1s and final10s holds. Endpoint velocity and
acceleration are zero. Shapes/timings/source/scoring/media layout were fixed
before new outcomes; no reference is reanchored to measured robot motion.

Flat/bank retain original10mm collision meshes. Nominal6deg bank is transverse
grade; off-center entry/exit produces additional longitudinal slope. Sampled
full corridor slopes are8.96/15.02/13.92deg for straight/S/eight. Native Mars
DEM resolution remains approximately94mm; it is not resampled to10mm. Mars
eight's sampled corridor12.385deg fails the historical12deg moderate slope
screen and is retained unchanged as rough-stress. Straight/S pass that older
static screen. These sampled terrain screens are not continuous collision or
single-contact guarantees. The physical world includes original rock/lava
assets, but selected corridors clear them; do not claim rock climbing.

Official error uses raw Gazebo pose and the analytic reference. Same-clock
XY distance measures timed tracking; nearest distance to the4097-sample route
polyline measures geometric tracking. Signed along/cross projections use the
current known reference tangent, not the initial fixed direction. The original
native summary's initial-axis along/cross values remain provenance, not the
official curved-route metrics. A figure-eight crossing may let nearest distance
select the other branch; phase and timed errors remain necessary.

Keep all12 original I109 application criteria, including moving spatial
RMS≤50mm/peak≤150mm, timed RMS≤75mm/full peak≤250mm and existing attitude,
speed and acceleration screens. Final2s must have goal distance≤20mm,
XY speed≤20mm/s, target-up error≤2deg, absolute tilt≤15deg and full-platform
angular-speed norm≤0.05rad/s (2.865deg/s). World-Z yaw rate alone is insufficient.
Passing this rotation tolerance is not exactly zero rotation or heading hold.
Full physical completion and acceptance are separate.

All nine episodes complete their full horizons without a physical failure or
retry. The fresh flat-straight lead reproduces all50 I109 arrays byte for byte.
There are136,509 rows/136,500 held5ms commands/682,500 controlled1ms steps;
setup solves are separate. All151 source/84input bindings remain unchanged.
Full1ms force telemetry exists only for the lead; other8 stepping is supported
by verified5ms ledgers and frozen5×1ms stepping, not a full force trace.

| Route | Flat | Bank | Mars |
|---|---|---|---|
| Straight | All12 pass | All12 pass | Spatial RMS/peak and both settling checks fail |
| S | All12 pass | All12 pass | Both settling checks fail |
| Eight | Goal-position check fails | All12 pass | Full-rotation check fails |

Five of nine pass every criterion. Flat eight becomes nearly stationary38.18mm
from goal; this campaign does not isolate why, and flat ground supplies no
terrain-change explanation. Mars eight's final2s goal maximum is0.440mm but
full angular speed reaches4.292deg/s. Mars straight reaches13.63mm goal distance
yet XYspeed39.76mm/s and fullangular18.90deg/s. The111.29mm S timed peak on
flat/bank is mainly timing lag, with spatial peaks13.59/21.14mm; do not describe
it as111mm sideways departure. Earlier rough-Mars phase/gap failures remain
unresolved; these different trajectories are not evidence those were fixed.

The independent verifier's original straight stage incorrectly expected0.6m/s
caps in generated design/mirror templates. Preserve its INVALID_EVIDENCE report.
The existing capacity policy keeps all3 templates at0.3m/s/original fingerprint
and changes live physical/mirror bounds to0.6m/s. A separately registered,
post-straight metadata-only wrapper corrects that check; all performance/window
fields and78 arrays are exactly unchanged. All151 prephysics source bindings
and84 inputs remain unchanged. No physical rerun, metric or threshold change
follows that analysis setup correction; the same wrapper serves later groups.

Media uses recorded Gazebo poses, actual physical top meshes and the original
terrain frames; MuJoCo supplies display only. Full videos show three terrains
at a common physical clock at2×; fixed10s goal clips run at1×. All cases and
goal windows remain visible. Compact reports/source and the dated iteration
record are tracked; videos/dense rollouts are local or in a named shareable
bundle. Codex/AI assisted orchestration, analysis, rendering and writing; the
presentation should disclose assistance and explain the actual equations.

[Fixed campaign, videos, plots and evidence](iterations/2026-11-29/baseline-demonstration-suite/README.md).

## 56. I-114: a wide Mars poster tour with the original feedback controller

The user asks for a substantially longer trajectory through many views for a
poster session, not the earlier5minute talk. A12m local tour was statically
accepted but superseded before physics after the user viewed its small map
footprint. Preserve its source/contracts as unrun planning, not failed control.

The final reference is59.165503m over23.4×34.9m of native MarsYard2021. Scenic
regions are southwestplain, westernrockfields/craterflank, NW/northern terrain
and NEplain. The existing native PolylinePath has38waypoints/37straightlegs/
36zero-velocity-and-acceleration reference corners, minimumleg0.5m. Cruise is
0.06m/s with1.5s ramps, initialhold1s; plannedstop1042.591719s and physicalend
1052.595s, giving slightly more than10s goalhold after5ms clock quantization.
Initialyaw60.255119deg/shaft−1rad, then freeheading. Actual robot rest at a
corner or arrival at the endpoint must be measured, not inferred from commands.

Route design uses an offline10cm geometric risk map and deterministic8-neighbor
A* through scenic regions, with obstacle inflation and sparse legal waypoint
segments. This is a reference-design tool outside the robot loop. Its geometry
cost prefers gentler slopes and avoids oversized nativefeatures; the live LQR
gets only the same referenceXY/velocity/acceleration, exact simulated body/
encoder state and native observer/contact estimates as before. It has no camera,
SLAM, online A*, future terrain-contact map or new dynamic predictor. Original
gains and0.3m/s design templates remain, with selected0.6m/s live belt caps.
The term `hardware` in code identifies the measured-state mirror boundary;
this is entirely simulation with Gazebo Harmonic/DART plant dynamics.

Planning failures are retained. One proposed lava route had177mm featureheight
and insufficient spawn clearance. A76.6m spline through independent A*anchor
legs introduced tiny6.44mm-radius spurs; larger-buffer rounding then lost scenic
regions or failed curvature checks. No physical run used those references.
The chosen native corner-stop path gives exact straight spatial segments and
smooth speed ramps; it changes reference design, not the feedback controller.

Final sampled geometry checks pass:11,858center/308,308corridor samples, maximum
center chord4.9984mm, corridorfacetmax22.1716deg/95th12.6083deg, relief0.332m,
spawnfeatureclearance0.784m and corridor mediumfeaturemax18.7mm. No planned
lava/bigrock climbing is claimed. All old moderate screens remain failed and
the tour is explicitly stress. These are sampled geometric checks, not a proof
of dynamics, traction, actual loaded contacts or continuous collision freedom.
Independent reference math agrees at40,114clocks; exact nearest-segment metrics
use certified KD-tree pruning. Timed error, phase-local projections and observed
spatial corridor coverage stay separate.

The final source/input protocol has192source-file and233input bindings, all
independently rehashed before rootGO and a canonical preflight. Scoped contracts
have distinct fixture/runner/reference/geometry/display scopes; repeated stages
are not added or described as the full repository suite. There is no newphysical
all50 paritylead; oldI113 reference reconstruction is a software check only.
The continuous run plans210,520rows/210,519 actual5ms holds/1,052,595 controlled
1ms steps, with setupsolves separate. Original50precision fields and native
telemetry remain; no full1ms force-causality recording or new journal is added.

The complete2×poster movie uses one large following3D view/fullnative physical
terrain plus a north-up map inset, actualtrail and fixed offline reference.
Scenic landmarks change camera bearing only. Three fixed20s normal-speed clips
240–260/480–500/920–940s and the full last10s are planned. Display footage does
not act on the robot. If the physical attempt ends early, show the entire
actualrecording and explicit termination/unvisited cards; never invent the
remaining journey. Keep all12 application checks, including final2s goal,
speed, balance and FULLangular norm≤0.05rad/s, separate from completion and
visual appeal.

The sole physical run reaches1052.595s without a fall, with both observedprocess
exits0/cleanup/integrity valid. All210,520rows/210,519holds and original50field
precision schema verify. Controlled1ms step count is1,052,595 from heldledgers
and frozen5×1ms stepping, not a fullsubstep force trace. All192source/233input
bindings remain unchanged. Sampled peakRSS7.33GB fits the declared memory plan;
no storage/controller change or physicalretry occurs. Primary/independent
222selected scalars/24arrays agree to1.42e−14/1.78e−15.

| Outcome | Measured | Fixed criterion |
|---|---:|---:|
| Moving spatial RMS / peak | 34.08 / 405.34mm | ≤50 / 150mm |
| Moving timed RMS / full peak | 47.50 / 416.87mm | ≤75 / 250mm |
| Target-up RMS / peak | 1.026 / 15.377deg | ≤3 / 10deg |
| Absolute body tilt peak | 21.219deg | ≤25deg |
| XYspeed peak | 1.1749m/s | ≤0.5m/s |
| 50ms3Dacceleration peak | 17.7387m/s² | ≤8m/s² |
| Final2s goal maximum | 0.1588mm | ≤20mm |
| Final2s XYspeed maximum | 0.0502mm/s | ≤20mm/s |
| Final2s fullangular maximum | 0.672deg/s | ≤2.865deg/s |

Seven of twelve checks pass, including full physicalcompletion and both final
settling checks. Allfive region near-ends are observed;5cm spatialbin coverage
within15cm is100/100/99.63/99.66/100%, whole99.8569%. This is a descriptive
projection metric, not proof of loadednativefeatures or uninterrupted travel.
The burst near607.63–607.80s is close to a607.665s referencecorner; timedpeak
occurs608.295s and geometricpeak617.800s. No unique observer/belt/terrain/
controller cause is isolated by this episode or the5ms contact snapshots.

Root adds a separately registered POSTHOC600–630s normal-speed diagnostic clip
selected toshow that worsttransient, alongside the five frozen products.
It is later reading/visualization, not a predeclared favorable selection or a
new physicalexperiment. The original5videos/metrics/gates/source remain.
Allnegative results, unrun planning stages and rejected reference geometries
remain. The baseline is retained; no new controller improvement is claimed.
The final poster movie is531.4s (8min51s) at2×, including a5s outcome card.
Four fixed normal-speed clips plus the later diagnostic make six videos total.
All7319 encoded frames decode; this is display coverage of one physical run,
with overlapping excerpts, not7319 independent states or six experiments.
The final three-page PDF and full recorded motion retain the failed peak checks.

[Route, results, poster media and reproduction](iterations/2026-11-29/mars-long-demonstration/README.md).


## 57. I-115: underside contact-view companion, with no control change

This is a post-record visualization of the single I-114 59.17 m Mars tour.
The original 3D scene is reused as decoded compositor input, while its map
panel is replaced by an enlarged underside diagram. The final H264 output is
re-encoded, so pixel identity is asserted before encoding, not for the lossy
MP4. The original I-114 movie, data, source and 7/12 application result remain.

The underside view removes the current rigid platform pose for display and
retains all three recorded internal joint angles. Screen right is platform
+X; screen down is +Y; the camera looks upward along +Z. Simulator and observer
points use the same saved current root transform. Green circles show actual
normal-load-weighted drive-patch centroids, with a larger ring for their
combined mean. Magenta crosses show the saved inferred equivalent mean. A
centroid can lie inside the sphere; x-ray glyphs keep it visible without moving
it onto the surface. Patch labels and actual/observer loads distinguish
geometric location from shell/belt actuation assignment.

The record contains four family means, not the complete collision-point cloud
or pressure distribution. Display a finite family mean only above0.05N summed
family load. Saved individual-contact counts use a separate0.05N threshold;
they are not a mask for the pressure-weighted means. The original run has no
positive fork/non-drive load and no empty inferred-record rows.

The native synchronizer did not save future points or chosen target times.
They are reconstructed offline from recorded current state/rates, inferred
loads and estimated plane, using the unchanged native algorithm. Each of four
virtual spherical supports takes its first future exposed sample, or its best
margin if no sample is exposed, within120ms. Adaptive sample density resolves
fast carrier/joint motion. A primary-command zero placeholder is sufficient
for reconstructing geometry/weights; it is not a replay of actuator commands.
No future state/contact truth or terrain map supplies those candidate points.

Solid hollow gold diamonds identify predicted-exposed supports. A thicker
outline highlights positive SAVED preparation blend. Native preparation can
also begin before exposure, so dashed gold shows a positive preparation weight
near an edge while still NOT exposed. A root reading found914 such sampled
row/patch pairs among1098 positive-preparation pairs at a1e-12 reading cutoff;
these are display samples, not independent physical events or all5ms states.
The full table lists patch, actual/inferred normal load, blend, chosen time and
EXP/EDGE state. Blend weight is neither contact probability nor future load.

A future virtual point is first expressed in its future patch material frame,
then moved to that patch's CURRENT pose:

```text
p_mapped_W = c_patch_now
             + R_patch_now @ R_patch_future.T
               @ (p_future_W - c_patch_future)
p_body = R_root_now.T @ (p_mapped_W - c_root_now)
```

For actual/observer points, only the second current-root transform is needed.
A dashed unexposed virtual support may lie outside its patch's exposed band;
therefore the label says current patch POSE. Gold does not depict a future
world contact that has already occurred. Directly measuring gold-to-green
separation on the current diagram is not a contact-forecast accuracy test.

At control state time t, truth is the last1ms Gazebo solver contact record,
logged at t rather than averaged over5ms. The observer uses the prior applied
5ms input and state increment, followed by wrench filtering and current-pose
support location. The preview uses the saved filtered estimated normal; its
held-plane history was checked across all210520 control rows. These histories
are not a measured wall-clock computation delay. The terminal new command was
logged but unheld and is labeled on the final-state/outcome display.

Audit coverage is5714 unique rows, the union of full-movie and normal-clip
schedules. Native chosen times match a direct margin selector exactly; saved
preparation weights agree within1.78e-15. Future/current patch pullback,
radius and signed-band arithmetic stay within4.4e-15m, with no exposed-band
violations. Reconstructing the stateless locator from the saved wrench matches
LOGGED inferred points/loads exactly. These are provenance/reconstruction
checks, not evidence of zero estimator error or accurate future contact.

The607.6s frame illustrates the distinction: actual beltA14.48N versus inferred
shellA17.31N, despite only1.47mm separation between equivalent means. It shows
an assignment mismatch; I-115 does not isolate its contribution to the later
motion burst. All original motion/transients remain in the full companion.
The600–630s normal-speed clip is explicitly selected after outcomes.

[Companion videos, legend and evidence](iterations/2026-11-30/mars-contact-companion/README.md).

The I-115 full companion closes at5314frames/531.4s and its1×diagnostic at601frames/30.05s. All5915encodedframes decode; actual encoded near-edge/correction/terminal/outcome views pass review. These counts describe two overlapping visual products of one old run, not new physical experiments. New source/config/audit/stills are preserved separately, with a portable video+derived-data bundle and the I-114 raw evidence identified by path/hash.
