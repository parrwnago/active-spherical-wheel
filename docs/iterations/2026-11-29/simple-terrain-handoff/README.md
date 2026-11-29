# I-109 — flat ground, longitudinal ramp and cross-bank diagnostics

**Status: six completed, sealed experiments; analysis complete.**
The user requests simple terrain so that terrain disturbance, contact transfer
and controller behavior are easier to distinguish. This study replaces the
Mars route with three controlled surfaces; it does not modify the original
baseline controller or the closed I108 result.

## Fixed geometry and route

All maps share the same10mm physical collision-mesh spacing and bounds,
friction/model parameters and straight reference. The flat control uses a
flat mesh too, avoiding a plane-versus-mesh representation change between maps.

- **Flat:** height zero throughout.
- **Ramp:** exactly flat before x=.25m; slope increases smoothly to6deg over
  .25–.45m, stays6deg through.75m and returns smoothly to zero through.95m.
  The robot finishes on a raised flat plateau, about52.55mm above the start.
- **Bank:** `height = y*tan(6deg)*window(x)` with the same smooth compact window.
  The centerline remains at height zero; cross-slope increases from0to6deg,
  then returns to exactly level ground. This isolates side-slope disturbance
  from longitudinal climbing.

The compact window is C2 at its four stations. Quantify analytic/mesh facet
differences and contact-curvature conditions rather than assuming the mirror's
tangent approximation is exact. Ground-contact verification belongs to setup,
separate from the controlled trajectory episodes. No rocks, holes, friction
patches, camera or terrain map is introduced into online control.

Reference: world[0,0]→[1.2,0]m, heading0deg, cruise.06m/s, start1s, speed ramps
1.5s, moving duration21.5s, planned stop22.5s and a10s goal hold through32.5s.
Initial shaft phase−1rad, platform yaw0deg, free heading. Visual bounds are
[-.3,1.5,-.4,.4]m; the Gazebo mesh padding gives physical bounds
[-.6,1.8,-.7,.7]m. Keep5ms control/1ms physics, original gain bank designed
with.3m/s belt caps, operating torque caps1.5/.6/.6N m and belt caps.6/.6m/s.

## Six fixed cases and evidence boundary

Run native N and smoother handoff S0 on each map, one fresh episode per case.
S0 reuses the I108 law, with enable index changed from4000to0 for this new
whole-route comparison. Matching,120ms load weight and3m/s² final belt-B slew
remain the same. Only belt B changes; this is not a new LQR gain design or a
two-belt implementation. Keep raw native demand and used output separate.
Original defaults remain unchanged; I108's failed decision remains unchanged.

Online control uses the contact-free StateMirror, exact simulated body/joint
measurements, momentum-observer contact estimates, feedforward and120ms local
kinematic preview. Analytic terrain and solver contacts are used by physical
simulation, initial placement and evaluation, not by the live controller.

This is a new route/terrain campaign, so old Mars all79 parity is inapplicable.
Require same-fixture paired initial physical/observer/prior-input identity,
native-input routing, actual used-input propagation and unchanged gain/cap
bindings. Use full1ms capture0–32.5s, including zero-normal tangential rows.
Preserve incomplete/fallen/stalled cases as observations, with no automatic
retry, map relocation or parameter sweep after seeing outcomes.

## Diagnostic questions and fixed reporting

Does the flat case already show sideways motion or contact-transfer trouble?
Does uphill terrain add along-path lag? Does a cross-bank add signed lateral
drift, and does it recover after the bank ends? Does S0 reduce command steps
without degrading the motion or stopping? These are separate questions from
whether the robot completes the route or satisfies every acceptance check.

Report signed along-clock and cross-path errors, finite-segment path distance,
estimated versus actual support, command components and actual held input,
platform tilt,50ms acceleration and full rotation. Retain the12original
absolute application thresholds with the explicitly changed route clock and
endpoint. Score the final2s at30.5–32.5s; world-Z spin is reported separately
from full angular norm. No success threshold is relaxed for a simpler map.

Label reference-station crossings, actual wheel-center station crossings and
contact-point terrain encounters distinctly. A center crossing x=.25m is not
necessarily first physical contact with the ramp. If a case never reaches the
terrain section, report that fact rather than claiming it tested traversal.

Fixed media: one native/S0 full0–32.5s comparison per map at2×, with a clear
geometry/profile plot and terrain markers. Display the actual physical mesh
or verify an equivalent renderer mesh; do not reuse the Mars scene. Register
source/settings, geometry checks, evaluation and media rules before launch.
Run serially in Gazebo Harmonic8.10/DART6.19.5 with ODE collision.

The design above was fixed before the six physical episodes. Results below
retain its scope and all earlier studies, including I108's rejected setting.

## Completed result

All six cases completed32.5s without a reported physical failure. Every case
reached both terrain stations and the goal region; none remained stuck before
the ramp/bank. All three native cases pass all12 unchanged absolute application
checks, including path following, balance, final position/speed and full-platform
rotation settling. S0 passes on flat and bank, but fails rotation on the ramp.

| Map / output | Peak sideways departure (mm) | Peak timed error (mm) | Final2s maximum goal distance (mm) | Final2s maximum full angular speed (rad/s) | Checks |
|---|---:|---:|---:|---:|---:|
| Flat / native N |7.046|43.540|1.387|.041180|12/12|
| Flat / S0 |7.180|43.540|.407|.007103|12/12|
| Ramp / native N |6.001|31.850|1.202|.017425|12/12|
| Ramp / S0 |6.785|31.850|1.248|.050770|11/12|
| Bank / native N |28.913|28.939|.311|.006817|12/12|
| Bank / S0 |28.913|28.939|.376|.007471|12/12|

The fixed final window is30.5–32.5s, not just the last sample. Full angular
speed must remain<=.05rad/s; ramp S0's.050770 narrowly exceeds it. Timed error
includes along-path delay and is distinct from sideways departure or distance
to the finite path segment. Application geometric peaks also include endpoint
overshoot: native flat/ramp/bank13.041/12.619/28.913mm during planned motion.
The video/whole-window and strict moving-window endpoints are retained as
separate registered reductions; the strict moving check excludes the stop row.

**What the simpler maps show:** baseline lateral departure is small on the flat
and uphill maps. The cross-bank produces a larger, recoverable29mm lateral
transient. At its8.720s peak, actual and inferred support are both shell A/rim,
both current and preceding belt commands are zero, and the two policies have
identical physical histories. This excludes an active belt command at that
sample as its explanation; it does not exclude earlier shell/controller action,
terrain forces or prior belt history. No clipping occurs in any of these six
cases. This does not establish that saturation is irrelevant on rough terrain.

The shared timed-error peaks occur at10.850/10.505/8.720s on flat/ramp/bank.
They precede the first modified B input and the first physical N/S0 divergence
(12.735/12.495/13.105s). Flat/ramp peaks have shell B/rim support; bank has
shell A/rim. S0 changes only B and does not test smoothing every A transition.
It cannot be judged a successful correction of those unchanged earlier peaks.

**This does not reproduce the severe I108 speed jump.** Native maximum belt-B
steps are only.005223/.005731/.011746m/s, all below the.015m/s study bound.
The slew limit is not exercised here. Matching and load weighting can still
change later inputs/history, but these trials do not validate suppression of
the old.579m/s step. Same-state output scope, actual used-input propagation,
paired initial physical/observer/prior-input identity and all132source/34input
bindings pass. Independent reduction agrees on5025fields, maximum discrepancy
2.84e−14. These are six physical cases, not5025 experiments or a repo test suite.

## Recovery after the terrain section

A separately registered **later descriptive audit**, not a new acceptance gate,
measures the first2s dwell after the wheel center crosses x=.95m with path
distance<=20mm, timed velocity residual<=20mm/s, native up error<=2deg and
absolute tilt<=15deg. Along-clock position lag is reported separately; this
motion band does not require complete timed-position catch-up or rotation rest.

- Ramp N enters at18.045s, .800s after the center station; S0 at18.265s,
  1.040s after its station. Dwell confirmation is2s later.
- Bank N enters at17.860s, .045s after its station. S0 is already in the band
  at its17.810s station. Flat N/S0 are also already in-band at the virtual station.
- No later band exits are observed through32.5s in any case.

Center passage is not last contact with the slope or a measured impact time.
An already-in-band result is not zero physical response latency. The audit
does not replace the separate final2s full-rotation requirement.

## Videos, report and decision

Each full recording uses a shared physical clock0–32.5s at2×. Left is native N;
right is S0. The visible terrain top matches the physical collision mesh.

- [Flat comparison](../../../../results/simple_terrain_handoff_20261129/publication/flat_full_stage02/flat_native_vs_S0_full_2x.mp4)
- [Ramp comparison](../../../../results/simple_terrain_handoff_20261129/publication/ramp_full_stage02/ramp_native_vs_S0_full_2x.mp4)
- [Bank comparison](../../../../results/simple_terrain_handoff_20261129/publication/bank_full_stage02/bank_native_vs_S0_full_2x.mp4)

**Decision: keep native LQR + momentum observer + inferred-contact feedforward
and existing120ms geometric preview.** No core code, gain bank, input limit or
default changed. Gentle6deg transitions at one phase/yaw/speed are handled
within the declared limits; this is not a general rough-terrain guarantee.
The old Mars gap stall and severe sideways departure are not declared fixed.
Its route, yaw, speed history and terrain all differ from this new campaign.
Higher gap-entry momentum, other initial phases and abrupt terrain remain
separate untested questions here.

Read the [four-page findings PDF](evidence/analysis/findings_stage02/I109-simple-terrain-findings.pdf)
or [terrain profiles](evidence/analysis/profiles_stage01/terrain_profiles.png).
The [primary report](evidence/evaluation/completed_stage01/report.json),
[independent report](evidence/verification/completed_stage01/report.json),
[comparison](evidence/verification/comparison_stage01/report.json),
[recovery audit](evidence/analysis/recovery_stage01/report.json) and
[cause/scope audit](evidence/analysis/cause_scope_stage01/report.json) keep
the separate definitions and all six outcomes. [Media QA](evidence/publication/qa_stage01/report.json)
verifies all978frames decode and the physical terrain/pose bindings.

Local raw/media root: `results/simple_terrain_handoff_20261129/`. The
[curation receipt](curation_receipt.json), [compact manifest](manifest.json),
[source manifest](source_manifest.json) and [exact sources](exact_sources.tar.gz)
bind the preserved artifacts. [Reproduction commands](../REPRODUCE.md) explain
the bound environment/inputs and later helper correction. Large rollouts and
videos remain in a separate local full archive or selected reading bundle.

The selected [video/context reading bundle](../../../../results/I109-simple-terrain-review-20261129.zip)
contains this study, the updated standalone context and all three videos.
It excludes the dense rollouts and simulator environment. Its hash receipt is
external to the ZIP to avoid a self-referential archive. Read the manifests
before treating a selected reading bundle as exact-source reproduction input.
