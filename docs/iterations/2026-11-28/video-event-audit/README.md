# I-92 — checking the four observed baseline video events

**Completed retrospective analysis of I-91 recordings; baseline retained.**
The observations reveal several distinct events. A displayed belt command does
not establish that a belt was touching the ground, and sideways motion can
either increase departure or bring the robot back. No new Gazebo trajectory,
controller change, tuning or acceptance threshold was introduced.

- [Six-page findings PDF](evidence/summary_stage02/I92-video-observations-verified.pdf)
- [Late-eight explanation](evidence/eight_late/INTERPRETATION.md) ·
  [timeline](evidence/eight_late/completed_stage01/late_eight_event.png)
- [Gap explanation](evidence/gap/README.md) ·
  [timeline](evidence/gap/completed_stage01/gap_diagnostic.png) ·
  [separate rim constraints](evidence/gap/constraint_stage01/two_rim_constraint.png)
- [Straight explanation](evidence/straight/README.md) ·
  [timeline](evidence/straight/straight_event_timeline.png)
- [Independent frame/command audit](evidence/verification_stage01/report.json) ·
  [pressure-point velocity identities](evidence/point_motion_stage01/report.json)
- [Original I-91 videos and acceptance results](../baseline-trajectory-suite/README.md)

## What each picture shows

The times below are physical simulation times from the video header, not the
2× playback time. The third starting shaft phase is **+0.9 rad**, not +9.0.

| Picture / physical time | Verified observation | Interpretation and limit |
| --- | --- | --- |
| Eight, 103.90 s | +0.3 physically loads shell B, +0.9 shell A; their estimates name belt B/A. Neither belt has pressure in that saved solver sample. | Both lose lean tracking on a shell before the violent shell/belt switching. Subsequent large LQR belt requests and clipping are real. The frame alone cannot assign acceleration to the belt. |
| Eight +0.9, 35.40 s | Both shell rims are loaded at the two sides of the equatorial gap. Actual motion is nearly zero despite nonzero unsaturated motor torques. | A real two-rim pause, with good observer load/point estimates. It escapes after the low-motion interval. Separate rim compatibility matters; the complete dynamic cause is not established. |
| Straight, 20.80 s | All three phases have only shell B pressure, despite some nonzero belt commands. | −1 is entering the large departure, +0.3 is already returning from an earlier departure, +0.9 is moving outward through shell rolling. These are different histories. |
| Straight, 22.40 s | −1/+0.3 still load shell B; +0.9 genuinely loads belt B. | +0.3 and +0.9 are returning toward the line; −1 is still departing and peaks at 22.575 s. A belt-supported lateral movement is not necessarily an erroneous movement. |

## Late-eight sequence: lean tracking, then contact switching

In +0.3, the robot returns to shell support at 102.575 s. Native body-up error
exceeds 2° at 102.890 s; absolute cross-path velocity exceeds 0.05 m/s at
103.105 s; renewed physical belt pressure appears at 103.220 s. The speed
crossing precedes that belt-pressure sample by 115 ms. In +0.9, return to shell
is 102.115 s, the 2° crossing is 102.565 s, and lateral-speed/belt-pressure
crossings share the 102.760 s row. Their order cannot be resolved at this rate.
At the 2° crossings, desired body-up has changed only 0.0030°/0.0023° since the
return to shell. Initially the body loses an almost unchanged lean target;
this is not evidence of a sudden requested lean change.

Later there is rapid real shell/belt alternation. For example, the command
preceding +0.3 at 103.800 s requests belt B 1.7983 m/s, of which 1.8118 m/s is
LQR and −0.0135 m/s rolling feedforward, clipped to 0.6000 m/s. For +0.9 at
103.400 s the analogous belt A request is 1.8575 m/s, clipped to 0.6000.
At exactly 103.900 s, physical support is shell B 9.84 N / shell A 18.20 N;
the observer selects the corresponding belt. The preceding held belt speeds
are +0.373/+0.342 m/s. In +0.3 that preceding command is transition preparation,
whereas the newly displayed 1.075 m/s request follows a new inferred belt mode.
These command stages must not be conflated.

The +0.3 inferred belt onset is **103.210 s**, before physical pressure at
103.220 s. Consequently a simple explanation that the observer is always late
is unsupported. Mode disagreement, balance loss, contact transfer and saturation
coexist; these recordings do not isolate their force-level causal shares.

## Gap: this is meaningful simultaneous contact

At 35.400 s shell A carries **3.165 N**, shell B **14.974 N**, with pressure
points at carrier-local x = +9.9955/−10.0045 mm, matching the two ±10 mm rim
boundaries. The ideal spherical footpoint from the recorded aggregate ground
normal falls inside the 20 mm gap. The HUD says shell B because that family
dominates; it omits the second loaded family. The observer estimates
3.141/14.957 N and an equivalent point only **0.195 mm** from truth.
An equivalent point between rims is a resultant, not a third physical contact.

XY speed remains below 1 mm/s while desired speed exceeds 10 mm/s from
**28.115–38.400 s**, then the robot escapes (118.3 mm/s at 40 s). Both belt
commands are zero; preceding shaft/shell torques are
[0.03128, 0.05824, 0.21914] N m, unsaturated. The averaged XY map condition is
about **1.16**, so this is different from the old near-parallel drive directions.

Separate frozen-pose kinematics give native-reference vertical point velocities
**+1.891/−1.521 mm/s** at the two rims. With reference body angular velocity fixed
at zero, the best full-3D joint-rate fit still has 2.405 mm/s combined residual
(native 2.431). This suggests a simultaneous-contact compatibility problem,
but does not prove a permanent mechanical jam or explain the complete stall.
Body rotation, support transfer or slip can permit escape. Shared aggregate
normal projections are explicitly approximate; individual rim normals/forces
were not saved. Full-3D residuals do not require a normal assumption.

## Straight: distinguish all three phases

**−1.0 rad:** seven reference rows at 20.430–20.585 s exceed 20 rad/s. At
20.585 s shaft/shell B raw references are +26.056/−91.896 rad/s; map condition
571.82, correct shell B, equivalent-point error 0.140 mm. Joint-velocity LQR
alone requests +5.473/−7.324 N m; totals +4.741/−7.190 clip to +1.5/−0.6 N m.
The current state/reference/pressure history is exactly shared with the actual
I-77 causal native case through 20.995 s, although emitted belt inputs first
differ at 20.685 s. In the old 0.30-cap intervention, limiting the whole
20.4–20.65 s reference cluster reduced later 20.4–24 s departure peak
148.934→21.979 mm; limiting one isolated pulse did not. This establishes an
initiating contribution in that old trial, not a new 0.60-cap cure. The current
peak is 151.014 mm at 22.575 s. See the
[historical exact-prefix report](evidence/straight/historical_prefix_report.json)
and [I-77 causal study](../../2026-11-27/baseline-deviation-cause/README.md).

**+0.3 rad:** an earlier 18.940 s spike has condition 822.12 and shaft/shell B
references +5.680/−18.306 rad/s, with correct support and point error 0.069 mm.
Shell B request −1.283 N m clips to −0.6. Stronger outward motion follows amid
intermittent shell/belt disagreement; departure peaks **124.601 mm at 20.560 s**.
Both supplied frames are already recovering. Separate causal contributions of
the spike and subsequent transfer remain unresolved. Old/current state and
pressure histories are bit identical for all 45 s despite 43 changed emitted
commands; six changed rows have contemporaneous belt pressure. Do not call all
changed commands unloaded or infer whole-interval traction from those samples.

**+0.9 rad:** map condition remains below 4.08 and raw joint references below
2.114 rad/s over 16–25 s. At 20.470 s outward cross speed is 129.7 mm/s; actual
shell B speed 7.619 versus reference 1.688 rad/s. Both belts are zero, support
is correctly assigned, and commands are unsaturated. First belt pressure in
this window is 20.855 s, after departure starts. This is excess shell/body
motion, without evidence for the same singularity mechanism. Its force cause
remains open. At 22.400 s, belt B carries 18.190 N; cross error +47.0 mm and
velocity −34.2 mm/s show motion back toward the path.

An independent pressure-point velocity decomposition checks the shell/body
geometry explanation. At 20.800 s all three loaded shell B point horizontal
speeds are below 0.5 mm/s while the root moves sideways: translation and
measured body/joint rotations nearly cancel there. At eight 103.900 s the
large measured shell-rotation term balances most of the large lateral root
translation. These are kinematic identities, not independent contributions to
force or acceleration. Belt-loaded rows omit belt material speed and are
labelled carrier-point motion, not complete surface slip.

## Evidence boundary, preservation and reproduction

All underlying physical runs are the unchanged **I-91 Gazebo/DART B060 native
baseline**: original gain-scheduled LQR, momentum observer, inferred-contact
rolling/holding feedforward and 120 ms geometric preparation; no heading
helper, camera or live dynamic forecast. Original design/gains retain 0.30 m/s
belts; physical/mirror operating caps are 0.60 m/s. Control/physics intervals
are 5/1 ms. Straight uses original moderate route, yaw 113°, 45 s; eight uses
original rough-stress route, yaw 158°, 133 s. Starting shaft phases are
−1/+0.3/+0.9 rad. Body state is exact simulation data, contacts are inferred
online; physical pressure is offline evaluation only. I-91 completion and its
**1/9 full acceptance result remain unchanged**.

Source/input hashes are registered before each new numerical reduction. The
straight follow-up explicitly selects extrema after its first audit; these are
retrospective diagnostics, not prospective causal experiment gates. Root checks
six full-case previous-input/command-ledger/clipping identities and twelve
frame selections. Independent review checks pressure-point decomposition and
hashes. MuJoCo 3.16.0 is used only for model kinematics/Jacobians; no physical
rollout, contact solve or controller update. The stateless straight support
reconstruction reproduces all audited inferred loads/points exactly. No new
full-repository test result is claimed.

Pressure is the **last physical solve sampled at each 5 ms state**, not every
force during the held interval. Current motion is paired with the preceding
command; the HUD's new command acts afterward. Saved aggregate ground wrench
cannot isolate signed belt traction. Missing individual normals/vector forces
and full 1 ms history limit causal claims. No computational-delay claim follows
from a wrong inferred family. The precise late-eight acceleration and gap
torque mechanism remain open.

Compact reports, plots, receipts and exact diagnostic scripts are under
`evidence/`. Original manifests describe their full local stages; omitted
reduced arrays/generated model/frozen source are in the complete local audit
bundle, not silently assumed present in the compact copy. The curation receipt
binds that bundle, all regular members and compact selections. Local raw root:
`results/video_event_audit_20261128/`; original full I-91 recordings/archive
remain under `results/baseline_trajectory_suite_20261128/`. See
[curation receipt](curation_receipt.json) and [compact manifest](manifest.json).
The [final verification record](verification.json) checks all 62 compact files,
238 full-audit inventory members, local bundle binding, 36 Markdown file links,
nine independently compared frame pressure rows and six PDF pages. Numerical
identities and presentation previews are checked separately from physics tests.

The first PDF stage (two narrative pages plus three plots) is retained; final
stage 02 adds completed per-phase straight findings. Its earlier exact source
is preserved before editing. No earlier result is replaced. Setup correction:
the gap task's unavailable bare `python` label-edit command exited 127 before
changing source; the registered analysis then ran in the existing environment.
The final Git whitespace check initially flagged the CSV writer's valid CRLF
line endings. Its registered bytes/hashes were preserved; the check was rerun
with CR-at-EOL allowed and ordinary whitespace checks retained.

Restore the audit bundle at its recorded root and the original I-91 inputs
before reproduction. Completed stage directories reject overwrites; reproduce
in a separate checkout/copy with unused output destinations, preserving
originals. Exact commands and qualifications are in each sub-report. Root checks:

```bash
.venv/bin/python results/video_event_audit_20261128/verify_frames.py
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 build/tools/bin/micromamba run -p build/gazebo-env python results/video_event_audit_20261128/point_motion.py
.venv/bin/python results/video_event_audit_20261128/build_findings.py
```

**Decision:** retain the fixed baseline. Record the two-rim stall, reference
burst and coupled lean/contact-mode event separately. This supports targeted
questions if investigation resumes; it does not authorize a new controller,
estimator or tuning campaign, or establish one common cause for every deviation.
