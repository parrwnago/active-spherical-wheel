# I-113 — more baseline trajectories on flat, bank and Mars terrain

All nine fixed episodes completed their full physical horizons without a fall
or retry. Five pass all12 acceptance checks. The fresh flat-straight lead
reproduces all50 original I109 precision arrays byte for byte. Completion is
separate from path, balance, goal and full-platform rotation acceptance.
The user requests videos and trajectories for presentation, using the
retained baseline without controller tuning.

| Route | Flat | Bank | Mars | Full comparison | Goal hold |
|---|---|---|---|---|---|
| Straight | 12/12 pass | 12/12 pass | 4 checks fail | [2× video](../../../../results/baseline_demonstration_suite_20261129/publication/straight_full_stage01/straight_three_terrains_full_2x.mp4) | [1× video](../../../../results/baseline_demonstration_suite_20261129/publication/straight_goal_stage01/straight_three_terrains_goal_1x.mp4) |
| S | 12/12 pass | 12/12 pass | 2 settling checks fail | [2× video](../../../../results/baseline_demonstration_suite_20261129/publication/s_full_stage01/s_three_terrains_full_2x.mp4) | [1× video](../../../../results/baseline_demonstration_suite_20261129/publication/s_goal_stage01/s_three_terrains_goal_1x.mp4) |
| Eight | Goal offset fails | 12/12 pass | Rotation fails | [2× video](../../../../results/baseline_demonstration_suite_20261129/publication/eight_full_stage01/eight_three_terrains_full_2x.mp4) | [1× video](../../../../results/baseline_demonstration_suite_20261129/publication/eight_goal_stage01/eight_three_terrains_goal_1x.mp4) |

Videos are local ignored files, not downloaded by a fresh checkout. The named
shareable bundle includes all six. A completed route does not imply the
robot settled: Mars straight's final2s goal distance stays within13.63mm but
its XY speed reaches39.76mm/s and full angular speed18.90deg/s. Mars S reaches
20.50mm goal distance and6.53deg/s full angular speed. Fixed limits are20mm,
20mm/s and2.865deg/s, respectively, together with the balance checks.

The111.29mm S timed peak on flat/bank is mainly reference timing lag; nearest
spatial peaks are13.59/21.14mm. Do not present timed error as lateral departure.
Free heading remains active; passing the angular-speed threshold is not a
claim of exactly zero rotation or path-facing heading.

| Map / route | Timed peak (mm) | Moving spatial RMS / peak (mm) | Final2s goal max (mm) | Final2s full angular speed max (deg/s) | Checks |
|---|---:|---:|---:|---:|---:|
| Flat / straight | 43.54 | 2.42 / 13.05 | 1.39 | 2.359 | 12/12 |
| Bank / straight | 28.94 | 11.24 / 28.91 | 0.31 | 0.391 | 12/12 |
| Mars / straight | 175.44 | 54.48 / 173.56 | 13.63 | 18.902 | 8/12 |
| Flat / S | 111.29 | 3.53 / 13.59 | 0.31 | 0.391 | 12/12 |
| Bank / S | 111.29 | 5.67 / 21.14 | 0.30 | 0.133 | 12/12 |
| Mars / S | 91.25 | 21.22 / 70.36 | 20.50 | 6.535 | 10/12 |
| Flat / eight | 78.74 | 5.64 / 41.98 | 38.18 | 0.052 | 11/12 |
| Bank / eight | 78.74 | 8.28 / 41.98 | 0.29 | 0.171 | 12/12 |
| Mars / eight | 79.40 | 18.21 / 75.55 | 0.44 | 4.292 | 11/12 |

The flat eight becomes nearly stationary38.18mm from its goal, despite passing
the moving-path and balance checks. Its cause is not isolated by this campaign;
do not call this a terrain disturbance on flat ground. Mars eight reaches its
goal closely but exceeds the rotation threshold. Straight Mars also exceeds
the50mm moving spatial RMS and150mm peak thresholds. These demonstrations
retain the baseline's limitations; no new recovery or gap fix is claimed.
Earlier rough-Mars multi-phase failures remain valid and are not superseded by
these new paths, timings, site frames and one starting phase.

[Four-page trajectory/results PDF](evidence/publication/findings_stage03/I113-baseline-trajectory-demonstrations.pdf)
and [all nine official metrics](evidence/evaluation/completed_stage01/report.json)
provide plots and exact criteria. Full videos run at2×; goal clips include the
entire planned10s at1×. For a short presentation, use a bank path to demonstrate
the working baseline, then a Mars goal clip to explain the remaining limitation.

Nine fresh serial Gazebo Harmonic/DART episodes use straight, S-shaped
and figure-eight paths on flat ground, the unchanged I109 transverse bank,
and the actual MarsYard2021 DEM with its original rock/lava features.
The native LQR, momentum observer, inferred-contact feedforward and existing
120 ms local geometric drive preparation remain unchanged. Original gains
and design limits remain; the tested 0.6 m/s operating belt caps are retained.
This is simulation, not hardware evidence.

| Route | Initial hold | Planned motion | Goal hold | Total |
|---|---:|---:|---:|---:|
| Straight, original I109 1.2 m cruise | 1 s | 21.5 s | 10 s | 32.5 s |
| S: [1.2u, 0.12 sin(2πu)] | 1 s | 45 s | 10 s | 56 s |
| Eight: [0.6(1−cos(2πu)), 0.12 sin(4πu)] | 1 s | 128 s | 10 s | 139 s |

S/eight use analytic quintic progress with zero velocity/acceleration at both
holds. Conservative geometric speed bounds are below approximately 0.06 m/s;
those settings precede new outcomes. All three terrains share the same LOCAL
route geometry and clock. Flat/bank use origin [0,0], rotation/yaw 0 deg;
Mars uses the existing fixed site [−2.4,10], rotation/yaw 113 deg. Shaft start
is −1 rad throughout and heading is free. This is one starting configuration,
not a robustness study across phases or a terrain-only causal experiment.
No route is reanchored to measured motion.

The fresh flat-straight lead reproduced all 50 original I109 precision
arrays byte for byte before the other eight cases. Lead keeps the original
1 ms trace; others retain 5 ms state/command/reference/contact telemetry while
physics remains 1 ms. No contact-force causal inference follows that sparse
logging. Static map coverage, slope/relief and rock clearance are recorded
before physics; setup and performance results remain distinct.

Keep all 12 I109 absolute application thresholds with each route's clock and
endpoint, including final 2 s full-platform angular-speed settling. Timed XY
error, spatial distance and phase-local lateral/along error are separate.
Nearest spatial distance alone cannot certify figure-eight branch order.
Completion does not mean path/balance/goal/rotation acceptance. Preserve
failures and incomplete recordings without favorable-case selection, tuning
or automatic physical retry.

Fixed media: three full route comparisons (flat/bank/Mars panels at the
same physical time, 2x), plus three fixed last-10-second goal clips at 1x.
All cases and entire goal holds remain visible. Render recorded Gazebo poses
on actual physical top meshes; MuJoCo supplies display only. Compact reports,
plots/PDF, exact sources, failed setup stages and reproduction will be tracked;
large rollouts/videos remain local or in a named shareable bundle.

Final scope: `results/baseline_demonstration_suite_20261129/protocol/design_scope_stage02.json`.
The earlier initial scope remains separately preserved. Completed outcomes
above do not replace the hypothesis, design or failed analysis stage.

Static review before physics: all nine coverage/spec/start feature-clearance
flags pass. Mars straight/S remain within the earlier moderate screens;
Mars eight reaches 12.385 deg in its sampled corridor versus the historical
12 deg limit and is retained unchanged as a stress case. Its failed screen
is not relabeled as a pass. Bank corridor full slopes are about 8.96/15.02/
13.92 deg for straight/S/eight because off-center transitions add longitudinal
slope; “6 deg bank” describes the nominal transverse grade, not a global bound.
These are sampled geometric checks, not contact or collision guarantees.

The native runner's legacy along/cross summary uses its initial fixed axis.
For S/eight it is preserved as provenance; official errors are recomputed from
raw states and the current analytic reference. The native Mars DEM retains
its approximately 94 mm sampling despite a generic world-option cell field;
flat/bank use the original 10 mm collision mesh.

The protocol is frozen at
`results/baseline_demonstration_suite_20261129/protocol/frozen_stage01/protocol.json`
(SHA `34746a395c7fb2b44bae3cfc0cf05a87ba2030cbcef383bc2a4ca283ca7309ad`).
Nine serial canonical preflights passed before the one durable batch launch.
Coordinator launch records are outside the campaign seal under
`runner/coordinator_launches/1796001492001494231/`; per-case actual exits are
under `campaign/processes/<case>/observed_exit.json`. Actual coordinator and all
child exits are0, and all cleanup checks pass. Closure audit verifies136,509
rows/136,500 held5ms commands/682,500 controlled1ms steps; setup solves are
separate. Full1ms telemetry exists only for the lead. The other8 step counts
follow verified5ms ledgers and the frozen5×1ms stepping, not force traces.

If the editor closes, this command attaches to the existing coordinator or
resumes valid closed jobs without overwriting/retrying a physical attempt:

```bash
.venv/bin/python results/baseline_demonstration_suite_20261129/runner/launch_batch.py \
  --protocol results/baseline_demonstration_suite_20261129/protocol/frozen_stage01/protocol.json \
  --campaign results/baseline_demonstration_suite_20261129/campaign --run
```

A nonzero/unobserved exit or failed integrity stops the coordinator. Preserve
that attempt and investigate; do not remove its folder to make it run again.

Analysis setup history: original independent `verification/straight_stage01`
incorrectly expected generated mirror/Gazebo template JSONs to use the0.6m/s
live operating caps. The established capacity policy leaves all three design
templates at0.3m/s and changes live physical/mirror bounds only. Preserve that
INVALID_EVIDENCE stage. A separately registered, post-straight metadata wrapper
checks the unchanged template fingerprint and live bounds separately; corrected
`verification/straight_stage02` passes integrity. Every performance/window field
and all78 signal arrays are byte-exact to the original reduction. The same fixed
wrapper is used for subsequent groups; no physics, controller, metric or
threshold changes. All151 frozen sources and84 inputs remain unchanged.

Final primary and qualified independent reductions agree on2,051 selected
scalars and234 shared signal arrays (maximum discrepancies2.22e−15 and
5.55e−14). The three group comparisons overlap this aggregate and are not extra
tests or episodes. The independent merge preserves all234 group series byte
for byte. All9 evidence-integrity checks pass, independent of5/9 performance
passes. Focused fixture/runner/primary/independent contracts have separate
scopes; this is not a full repository test-suite claim.

Preservation and sharing:

- [Compact evidence manifest](manifest.json), [exact source archive](exact_sources.tar.gz)
  and [source inventory](source_manifest.json) are tracked. The archive labels
  original frozen source, earlier failed/tested source and later separately
  registered metadata/aggregation source accurately.
- [Portable presentation ZIP](../../../../results/I113-baseline-demonstrations-presentation-20261129.zip)
  contains all six videos, the PDF, current teaching/context notes and compact
  reports/source, with checked member hashes. Large raw arrays are separate.
- Full local raw archive:
  `results/I113-baseline-demonstrations-full-evidence-20261129.tar.gz`.
  [Curation receipt](curation_receipt.json) records its hash/member checks and
  verifies prior evidence and frozen inputs remain unchanged.
- [Reproduction commands](../REPRODUCE.md#i-113-nine-native-demonstrations-on-flat-bank-and-mars)
  explain restoring exact paths and reducing without new physics. Existing
  sealed outputs must not be overwritten.

Preservation completed:563 compact files (19.30MB),251 exact-source members
(0.69MB) and8,400 fullraw members (697.21MB). Every archive member's size/hash
is verified and original study/input bytes remain unchanged. The first curator
attempt stopped before output because it did not resolve repository-relative
publication-manifest keys; failed source/error/diff and the corrected outside-
study curator are retained explicitly. This packaging correction does not
alter the frozen study, publication manifest, performance results or controller.

Tools and attribution: Gazebo Harmonic/DART provides plant dynamics; MuJoCo
provides the existing controller mirror and recorded-pose display. The native
[MarsYard2021 terrain assets](https://github.com/LeoRover/leo_simulator-ros2)
come from Leo Rover/Fictionlab's MIT-licensed `leo_gz_worlds`. The physical world
includes its original rock/lava assets, but these selected corridors clear those
features; these videos demonstrate uneven-ground travel, not rock climbing.
Exact simulation state and simulated encoder state supply the controller; neither
camera/SLAM nor physical-robot evidence is claimed. Codex/AI assisted experiment
orchestration, analysis, rendering and documentation; presentation authors should
explain the equations, inspect the videos and disclose this assistance.
