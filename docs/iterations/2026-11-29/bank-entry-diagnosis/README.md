# I-110 — diagnose native bank-entry departure before choosing a fix

**Status: saved-data physics, control and independent analyses completed.** No new physical episode,
controller, perception input, gain, operating limit or default is part of this
step. The user asks us to choose the best next action after correctly noting
that four-camera mapping and extra mapped lean were already tried.

The baseline follows the simple cross-bank with a recoverable28.9mm sideways
excursion. Passing the I109 acceptance limits does not mean that this transient
is absent. The purpose here is to distinguish estimation, normal filtering,
balance reorientation and applied drive response using the existing recordings.

## Fixed comparison and evidence boundary

Use the three native I109 cases: flat, longitudinal ramp and transverse bank.
Same1.2m straight route, shaft−1rad/yaw0/free heading, .06m/s cruise,
original LQR/momentum observer/inferred-contact feedforward/120ms local preview,
.6m/s operating belt caps and Gazebo Harmonic8.10/DART6.19.5 with ODE collision.
The original32.5s recordings and their final2s acceptance results remain closed.

All three cases are reported over0–32.5s, with a fixed bank-entry focus5–13s.
This is a **posthoc diagnostic with I109 peaks and results already known**,
not a blind experiment. Each reducer binds its exact source, dependencies,
settings and saved inputs before opening its numeric arrays. Header/schema and
source inspection precede registration. No accepted performance gate is changed.

Keep these distinct:

- Recorded physical facet and pressure-weighted normals.
- Intrinsic equivalent single-contact normal inferred from wrench and radius.
- Observer interval/filtered wrench and its intrinsic normal.
- Controller normal after its20ms or200ms rim filter/axis hold.
- Desired and actual body-up direction, wheel-center and whole-COM motion.

A state at time t precedes the new command held over[t,t+.005). Five recorded
1ms solves lead to the next control state. A last-solve pressure sample is not
a five-solve interval force. Correct support identity at peak does not establish
that all preceding contact/normal estimates were correct.

Descriptive onsets use2/5/10mm sideways departure and10mm/s lateral velocity,
with50ms dwell after5s. These are timeline markers, not new success thresholds
or identified physical disturbance latency. Record all-map outcomes, including
missing crossings. Separate signed Newton balance for whole COM from the
kinematic root-relative displacement/velocity identity. Neither provides an
actuator-versus-terrain causal percentage.

## Findings

**There is early downhill-compatible belt action.** At7.000s, belt A is the
inferred loaded support at18.247N. The preceding5ms physical mean pressure
independently confirms belt-A loading at about18.248N. The newly issued belt-A
speed is+23.359mm/s; its near+Y surface direction corresponds to about
−23.356mm/s wheel-center Y motion under a translation-only no-slip interpretation.
The planned rolling feedforward is only−0.0277mm/s. Most of that loaded belt
request therefore comes from native LQR feedback, with preparation weight zero
on the belt. The preceding applied A speed is also positive,+24.485mm/s.

This verifies a sideways-compatible control request during the beginning of
the departure. The later8.720s peak has shell-A support and zero belt commands;
that peak frame cannot exclude the earlier A contribution. A velocity projection
is not a contact force, and the state/preceding pressure at7s precedes the new
23.359mm/s command. LQR body-balance and motion objectives contribute opposing
terms. The logs do not establish that the early action was unnecessary, a
sign error, or the unique cause of the eventual departure.

**The observer accurately follows the physical interval wrench here.** Over
the fixed5–13s bank window, interval-force disagreement is0.000124N RMS;
the intrinsic normal of equivalently filtered physical versus observer wrench
differs0.00235deg RMS. These are interval/filter-matched comparisons, not claims
that instantaneous mesh-facet and equivalent support normals are identical.
Controller normal versus5ms pressure-normal difference is0.592deg RMS, with
2.741deg maximum. Normal filtering, static holding feedforward, rolling
references and inferred loads reconstruct exactly from the recorded state
and saved filter seed. No total-command clipping occurs.

**Both real COM translation and balance reorientation contribute to visible
wheel-center motion.** At8.720s, relative to5s:

`wheel-center Y shift −28.883mm = whole-COM shift −16.188mm + relative shift −12.695mm`.

The absolute wheel-center path departure is28.913mm; the5s anchor accounts
for the small difference. The relative term reflects motion of the wheel
center with respect to COM as the robot changes posture. This signed kinematic
identity is not an allocation of causal percentages to controller and terrain.
At the peak, desired cross lean is5.681deg and actual5.880deg, with full
body-up tracking error0.203deg. The platform is largely following the lean
reference while the wheel is off the path. Its desired up direction is
intentionally different from the ground normal.

## Timing and interpretation

All entries below require50ms dwell; they are descriptive threshold crossings,
not measured impact times, computation delay or unique causal latency:

| Bank signal | First entry (s) |
|---|---:|
| Physical last-solve facet cross angle reaches0.5deg |6.735|
| Observer intrinsic cross angle reaches0.5deg |6.780|
| Controller cross angle / desired lean reaches0.5deg |6.795|
| Absolute lateral speed reaches10mm/s |6.790|
| Absolute lateral departure reaches2mm |6.820|
| Actual cross lean reaches0.5deg |6.835|
| Absolute lateral departure reaches5mm |7.080|
| Absolute lateral departure reaches10mm |7.360|

The first excursion spans the changing bank normal and the belt-A-to-shell-A
transfer. A separate oscillatory shell/rim event occurs around10.1–10.8s.
Flat and ramp cases also show equivalent-normal changes on rims; an ideal
wrench estimate does not make that equivalent direction a mesh-facet normal.
All three maps remain visible in the reports; no favorable case replaces one.

The evidence points toward the **coupled balance and travel response**, rather
than a large momentum-observer force error or a wrong drive at the peak. It
does not uniquely separate passive terrain effects, early loaded-belt action,
normal filtering and subsequent shell feedback. Strong causal attribution or
a claimed fix would require a separately declared intervention.

## Decision and next hypothesis

Keep native LQR, momentum observer and existing feedforward/preview; keep
cameras parked. No new controller has been accepted or enabled. Changing the
observer family is not supported by the force-estimation evidence from this case.

A focused next hypothesis is **consistent balance and rolling references**:
native desired lean changes, while body angular-rate references are zero and
rolling allocation assumes zero reference body rotation. Any future trial
should coordinate the required lean motion with wheel/joint references and
actuator feasibility. Earlier I87/I88 rate-only changes sharpened transients;
adding an angular-rate term alone is not a demonstrated solution. This remains
a proposal, not an implementation or proof that this inconsistency caused
all29mm. Terrain preview can be revisited only if a specific useful interface
is demonstrated.

## Deliverables and verification

Read the [four-page findings PDF](evidence/publication/findings_stage02/I110-bank-entry-diagnosis.pdf)
and [aligned bank-entry plot](evidence/publication/findings_stage02/aligned_bank_diagnostic.png).
The [physics report](evidence/physics_audit/completed_stage01/report.json),
[control report](evidence/control_audit/completed_stage01/report.json),
[independent report](evidence/verification/completed_stage01/report.json) and
[selected comparisons](evidence/verification/comparison_stage01/report.json)
preserve the numerical definitions and all three cases. Independent MuJoCo
recorded-state COM kinematics agree with the analytic reduction; contact-force,
angle, timing and command checks pass. Neither method integrates physics.

Four physics arithmetic contracts, six control frame/filter/ledger contracts
and four independent frame/kinematic/force contracts pass. These are separate
scopes, not a full repo suite or additional physical trials. Some state summaries
include[5,13], while completed-hold metrics use(5,13]; preserved endpoint
comparisons explain their tiny normal-RMS differences without changing data.

Force closure includes signed zero-normal tangential rows. Dropping those rows
raises the bank5ms force residual from0.000162N RMS to0.12750N RMS. Complete
force closure and last-solve pressure classification have different purposes.

Preserve the stage01 registration-only seal self-lookup error and its corrected
physics stage02, and the stage01 publication variable-shadowing setup failure
and corrected findings stage02. Neither failed stage ran new physics. Frozen
producer sources/results remain unchanged. PDF QA uses source figures and PDF
structure; no PDF rasterization is claimed.

[Reproduction commands](../REPRODUCE.md), [curation receipt](curation_receipt.json),
[manifest](manifest.json), [exact audit/dependency sources](exact_sources.tar.gz)
and [source manifest](source_manifest.json) accompany this study. The new local
full archive preserves this audit tree; the original I109 dense inputs and
models remain in their separately identified, hash-bound archive.

Local evidence: `results/bank_entry_diagnosis_20261129/`. The original bank video
and closed I109 campaign remain in the [preceding study](../simple-terrain-handoff/README.md).

The selected [reading bundle](../../../../results/I110-bank-entry-diagnosis-review-20261129.zip)
contains this study, current context and the unchanged I109 bank comparison
video. It is a reading package, not the original dense-input/environment
archive. Its final ZIP hash receipt is external to avoid self-reference.
