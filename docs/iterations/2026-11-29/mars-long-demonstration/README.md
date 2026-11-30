# I-114 — a longer native Mars demonstration

The continuous **59.17 m tour** covers a **23.4 × 34.9 m** area of the native
Mars yard. It completes **1,052.595 s** of simulation without a fall and meets
the final goal and rotation-settling tolerances. The main poster video lasts
**8 min 51 s at 2× speed**. Controller, observer, gains and operating limits
are unchanged.

The run passes **7 of 12 application checks**. Brief harsh corrections remain,
including a 405 mm departure. The complete footage retains those events.
This is a broader demonstration of the baseline, with no controller-fix claim.

| Product | Physical window | Video |
|---|---:|---|
| Full scenic poster tour, 2× | 0–1052.595 s plus 5 s endcard | [Watch full movie](../../../../results/mars_long_demonstration_20261129/publication/full_stage01/mars_long_full_2x.mp4) |
| Western rock-field views, 1× | 240–260 s | [Watch](../../../../results/mars_long_demonstration_20261129/publication/grades_stage01/mars_long_grades_1x.mp4) |
| Western crater flank, 1× | 480–500 s | [Watch](../../../../results/mars_long_demonstration_20261129/publication/transition_stage01/mars_long_transition_1x.mp4) |
| Northeastern plain views, 1× | 920–940 s | [Watch](../../../../results/mars_long_demonstration_20261129/publication/cross_slope_stage01/mars_long_cross_slope_1x.mp4) |
| Final goal hold, 1× | 1042.595–1052.595 s | [Watch](../../../../results/mars_long_demonstration_20261129/publication/goal_stage01/mars_long_goal_1x.mp4) |
| Posthoc correction diagnostic, 1× | 600–630 s | [Watch; selected after outcomes](../../../../results/mars_long_demonstration_20261129/publication/diagnostic_posthoc_stage01/mars_long_diagnostic_1x.mp4) |

The first five products and their windows were fixed before physics. The sixth
clip was selected afterward to show the worst transient; its banner explicitly
identifies that later selection. It adds no physics or metric changes.

[Three-page route/results PDF](evidence/publication/findings_stage02/I114-long-Mars-demonstration.pdf)
· [Primary report](evidence/evaluation/completed_stage01/report.json)
· [Observed section coverage](evidence/evaluation/completed_stage01/sections.json)
· [Broad route map](../../../../results/mars_long_demonstration_20261129/fixture/scenic_polyline_plan_stage01/scenic_polyline_route_map.png)

Videos and dense arrays remain local, outside Git. The shareable bundle is
[the presentation ZIP](../../../../results/I114-Mars-long-demonstration-presentation-20261129.zip);
the separate full raw archive is
`results/I114-Mars-long-demonstration-full-evidence-20261129.tar.gz`.
The ZIP contains all six videos, the final PDF, context/handoff notes, selected
reports and exact-source archive. It does not contain the dense rollouts or a
complete executable environment. Repository-relative links in copied notes
refer to the checkout; the ZIP's own README lists its portable media.

[Compact inventory](manifest.json), [source inventory](source_manifest.json),
[exact sources](exact_sources.tar.gz) and [preservation receipt](curation_receipt.json)
retain 396 compact files (17,056,564 bytes) and 452 verified source/metadata
archive members. The full raw archive has 3,628 verified members and
869,962,496 compressed bytes. All original study and registered input bytes
remain unchanged. These inventories include rejected planning, setup failures
and 53 later reading/QA files; their counts are not test totals.

[Independent preservation review](preservation_review.json) and
[delivery receipt](delivery_receipt.json) record the later archive/link check
and the final ZIP's verified member count and hash.

| Archive | SHA-256 |
|---|---|
| Exact sources | `31473a95bea106ee0d8df7bd7dae5175cca4a0a132992cc8b256364a03422075` |
| Full local raw evidence | `85fbbd78cda4f340e62bbfce4d18f09f1e54936e14f82e4ac00550888019cd62` |

| Measured outcome | Value |
|---|---:|
| Physical duration / precision rows | 1052.595 s / 210,520 |
| Moving geometric RMS / peak | 34.08 / 405.34 mm |
| Moving timed RMS / full timed peak | 47.50 / 416.87 mm |
| Final 2 s goal maximum | 0.1588 mm |
| Final 2 s XY speed maximum | 0.0502 mm/s |
| Final 2 s full angular-speed maximum | 0.672 deg/s |
| 5 cm route bins observed within 15 cm | 99.8569% |
| Fixed application checks passed | 7/12 |

All five planned regions have recorded samples near their ends. Spatial-bin
coverage is a descriptive projection onto the reference, not proof of
uninterrupted traversal or loaded rock/lava contacts. Passing the 2.865 deg/s
rotation tolerance does not mean exactly zero spin. One route/start does not
establish general terrain robustness.

Five peak checks fail: geometric error 405 mm versus 150 mm, timed error 417 mm
versus 250 mm, body-to-target up error 15.38° versus 10°, XY speed 1.175 m/s
versus 0.5 m/s, and 50 ms 3D acceleration 17.74 m/s² versus 8 m/s². The burst
occurs around 607.63–607.80 s, near a planned reference corner at 607.665 s;
the largest spatial departure occurs at 617.8 s. This timing does not isolate
a unique belt, observer, controller or terrain cause. The final goal hold
passes position, speed, balance and full-platform rotation checks.

The user rejected the initially accepted 12 m map as too local for a poster
session. That route was superseded before physics. Its source and contracts
remain preserved as unrun planning. Larger spline proposals introduced tight
backtracks, while later rounding attempts either lost scenic regions or failed
curvature checks. Those are retained planning failures, not hidden physical
retries. The iteration log records each stage and its setup corrections.

The accepted fixed route runs from the southwest plain through western rock
fields and the crater flank, then northwestern/northern terrain and the
northeastern plain. It uses the existing native `PolylinePath`: 38 waypoints,
37 straight moving legs and 36 interior reference stops. Each corner has zero
reference velocity and acceleration; actual robot rest there is not assumed.
Minimum leg length is 0.5 m. Cruise speed is 0.06 m/s, with a 1 s initial hold
and 1.5 s speed ramps. Reference motion ends at 1042.591719 s; rounding the end
upward to the 5 ms feedback grid provides slightly more than 10 s of goal hold.
Initial yaw is 60.255119°, shaft phase −1 rad, followed by free heading.

An offline 10 cm geometric costmap and deterministic A* search selected the
fixed reference through scenic regions, with obstacle inflation and legal
waypoint segments. It does not add an online map or planner to the robot loop.
The live architecture remains native LQR, momentum observer, inferred-contact
feedforward and the existing 120 ms current-local-plane geometric preparation
of the incoming drive. Live belt caps are 0.6 m/s; original 0.3 m/s design
templates, gains and motor torque limits [1.5, 0.6, 0.6] N m remain unchanged. Exact
simulated body and encoder state are used. No camera, SLAM, new contact
estimator or dynamic contact predictor is added.

The full 47 × 47 m MarsYard2021 DEM and original rock/lava feature poses are
retained. Static validation uses 11,858 center samples and 308,308 corridor
samples, with at most 4.9984 mm center spacing. All nine mandatory checks pass:
spawn feature clearance is 0.784 m, corridor maximum facet slope 22.17°
(95th percentile 12.61°), relief 0.332 m, and sampled medium-feature height at
most 18.7 mm. There is no planned lava or big-rock climbing. Older moderate
terrain screens fail, so the tour is labeled stress. These sampled checks do
not certify dynamic traversal or every terrain type in the yard.

The physical simulator is Gazebo Harmonic 8.10.0 with DART 6.19.5 through
physics 7.5.0 and ODE collision. MuJoCo supplies the existing controller mirror
and later display; it is not the physical plant. The recorded environment is
Python 3.12.16, NumPy 1.26.4 and MuJoCo 3.16.0. No heavy rendering ran during
physics. A known-PID monitor recorded a sampled 7.33 GB peak RSS and no sampled
swap; its own OS exit was not supervised and is not claimed as an exit code.

The source/input protocol is
`protocol/frozen_stage01/protocol.json`, SHA-256
`a9f19c3bc3ab4577d26ef6c51c3ce7f8ba280f4e45ddf126184d809d6b3cc729`
under `results/mars_long_demonstration_20261129/`. All 192 source-file and
233 input bindings pass preflight and remain unchanged after the run. These
are file bindings, not test or coverage totals. The original 50 precision
fields, 210,519 actual 5 ms holds and 1,052,595 controlled 1 ms steps verify.
Step counts come from the held-input ledger and frozen stepping code; no full
1 ms force trace supports unique substep causal attribution.

The child and durable coordinator both have observed exit 0; cleanup, seal and
closure audit pass. Independent reductions agree on 222 selected scalars and
24 signal arrays (maximum differences 1.42e−14 and 1.78e−15). There is no new
physical parity lead: reconstructing the older 6501-row reference is a software
check only. Earlier physical parity evidence remains in I-109/I-113.

The movie uses actual recorded Gazebo poses on the native physical terrain and
feature meshes, without display dynamics or invented future motion. Camera
landmarks affect the view only; the full-yard inset shows orange reference and
cyan actual trail. The main product samples every 0.2 s at 10 fps; normal clips
sample every 0.05 s at 20 fps. All 7,319 encoded frames decode across the six
overlapping products. Final PDF02 makes text-only qualifications to PDF01;
original plots, metrics, gates and earlier stages remain preserved. Later
reading, posthoc and PDF wrappers have their own source/registration receipts
outside the frozen physical-source set.

[Reproduction boundaries and numeric commands](../REPRODUCE.md) explain the
required exact source, external inputs and dense archive. To attach safely to
the historical coordinator after editor closure, use:

```bash
.venv/bin/python results/mars_long_demonstration_20261129/runner/launch_batch.py \
  --protocol results/mars_long_demonstration_20261129/protocol/frozen_stage01/protocol.json \
  --campaign results/mars_long_demonstration_20261129/campaign --run
```

The coordinator recognizes valid closed jobs. Unknown/nonzero exits or
integrity failures stop it. Do not delete or overwrite an attempt to force a
rerun; a saved scientific failure remains a failure even when its process
exits normally. A new simulation needs a separately registered campaign.
Earlier studies and user-owned untracked firmware remain untouched.
