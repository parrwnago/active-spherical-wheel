# DHP-01: opt-in DH-preview controller with heading hold, traction guard and slope-graze avoidance

Status: **implemented as an opt-in package and evaluated on a MuJoCo five-seed
terrain ensemble. The default controller and all existing modules are unchanged.
No default change is proposed.**

> **Follow-up, [DHP-02](../dh-preview-map-free/README.md): the gain over native
> below depends on the terrain map.** The robot cannot know the terrain in
> advance. With native's own observer estimate instead of the map, the same
> controller ties with native on paired RMS (23/18, p = 0.53). It is also less
> robust on slick ground with or without the map: in replicas it falls in about
> a third of slick runs, and native never does. Read this entry as a map-based
> study, not as a hardware-relevant improvement.

DHP-01 belongs to a separate design lineage. It was developed in the TheSphere
research repository and is ported here under `src/spherical_wheel/dh_preview/`.
It uses the exact simulated state plus the known terrain map, so it does not
compete with the native controller on equal sensing (see
[Information boundary](#information-boundary)).

- [Full benchmark: every run and every case](results/full_benchmark.md) · [figure](full_benchmark_by_seed.png)
- [Development ablation: one layer at a time](results/ablation_4cases.md)
- [Manifest: campaign file hashes and the port check](manifest.json)
- Runner: [scripts/run-dh-preview-mobility.py](../../../../scripts/run-dh-preview-mobility.py) · tests: [tests/test_dh_preview_controller.py](../../../../tests/test_dh_preview_controller.py)

## Result in plain words

The benchmark has 46 distinct mobility jobs: 10 cases on terrain seeds
7/1/2/3/4, with flat_circle counted once because its terrain does not depend on
the seed. Every job starts at phase +0.30 rad and uses the original gates, input
bounds and start states.

| configuration | completed | physical stops | passed (original gates) | moving RMS, median | paired moving RMS vs hardware: lower/higher (sign test p) |
|---|---:|---:|---:|---:|---|
| GitHub hardware (default) | 46/46 | 0 | 35/46 | 20.3 mm | n/a |
| Original combined DH preview | 40/46 | 6 | 26/46 | 27.6 mm | 11/29 (0.006) |
| **DHP-01** | 44/46 | 2 | 36/46 | 17.5 mm | 33/11 (0.0013) |

Against the original DH preview, DHP-01 has lower moving RMS in 34 of the 39
jobs that both completed (p = 2.4e-6).

The original DH preview tracked clearly worse than the native controller on
this ensemble. With the three new layers it has lower tracking error than native
in three of every four paired jobs, and four of its six physical stops are gone.

What the result does **not** show:

- **DHP-01 is not better everywhere:**
  - It still has two physical stops (bank_circle s2, slick_figure8 s2); native has none.
  - bank_circle tracking regresses: median 44 mm against native's 24 mm.
  - Seven completed runs never come to rest at the end; native has none.
  - Both extra start phases of rough_figure8 s7 fail; native passes both.
- **The pass count is not a robust endpoint here** (see [Protocol](#protocol)).
  The difference between 35 and 36 passes is not evidence either way.
- **The evidence is MuJoCo only**, on one plant model, and DHP-01 has more
  information than native. There is no Gazebo, hardware or sensor-limited
  evidence.

## Information boundary

| | native `hardware` mode | DHP-01 |
|---|---|---|
| Robot state | exact simulated state (as the harness provides) | exact simulated state |
| Ground at the contact | a momentum observer and support locator estimate the loaded surface, contact point and ground plane; it reads no contact and no terrain map | the known terrain map (normal and height) |
| Models inside the controller | flat-ground gain library | analytic DH-model LQR, plant geometry, MuJoCo mass matrix (heading law), DH forward kinematics (preview) |
| Solver contact forces | not used | not used. They are measured after the command for the log only; a test asserts that control never calls `mj_contactForce` |
| Private physical roll-outs | none | none. Sampling is disabled; the preview is constant-velocity kinematics |

DHP-01 is therefore a known-terrain, exact-state study. To make it a hardware
candidate, it would first need a terrain/normal estimate and a support estimate
in place of the map. DHP-02 does this with native's own estimator, and the gain
over native disappears.

## Controller structure

The default composition is built by `cap_preview_variant(**DEFAULT_SETTINGS)`.
Layers marked `*` are new in DHP-01; all other layers are ported unchanged.

```text
path reference (xy, v, a)
  |
  v
DHPreviewCapture                     dh_preview_policy.py
  | within 16 mm of the equatorial gap: 120 ms constant-velocity DH-FK preview
  | picks the incoming rim side; the choice is held for 100 ms
  v
inner controller (method resolution order, outermost first)
  * SlipGuardMixin.command           cap_switch.py      traction guard on the shell at the contact
  * HeadingMixin.set_reference       heading_control.py unloaded-shell speed reference from yaw-row momentum
    DampedPhaseDH / DampedVelocityDH damped_capture_sampling.py, regulated_capture_sampling.py
                                     rolling-reference allocation; reference limits 4 rad/s, 20 rad/s^2
    VelocityCaptureDH / ComputedCaptureDH   velocity_capture_sampling.py, model_based_sampling.py
                                     capture-model acceleration reference
    TrackingGeometryGapDH / TerrainGeometryGapDH / GeometryGapDH
                                     tracking_gap_control.py, offroad_gap_control.py, gap_control.py
                                     geometric balance reference on known terrain, rim support at the gap,
                                     grouped shell gains, quasi-static gravity feedforward
    DHReferenceV4                    fire_test_controller.py, dh_blend.py
                                     yaw-align supervisor near a pole; +/-1 deg memoryless shell/belt
                                     law blend at the 15.47 deg polar cap
    AnalyticBalanceLQR               balance_lqr.py, dynamics.py, kinematics.py
                                     analytic DH-model LQR gain library (yaw-rate weight 2)
  |
  v
[tau_shaft, tau_A, tau_B, belt_A, belt_B], clipped to [1.5, 0.6, 0.6, 0.3, 0.3]
```

### New layer 1: heading hold through free-shell momentum (`heading_control.py`)

The floor contact has no torsional friction (MuJoCo `condim 3`), and a single
point contact below the centre exerts no vertical moment. The yaw-row
generalized momentum is therefore nearly conserved. When the loaded shell
changes speed about its tilted axis, the platform yaws. In the original DH
preview this was about ±4.5° during lateral motion, and the net heading drifted
freely.

The unloaded shell turns about the same axis. The layer sets that shell's speed
**reference** so that the yaw-row momentum matches a desired yaw rate; it does
not add a torque, which the LQR would undo:

```text
w_free_ref = w_free + (M55 / M5f) * (r - r_des),   r_des = r_ref - k * wrap(psi - psi_ref)
```

Here `M` is MuJoCo's mass matrix (the fork yaw row) at the current state, so no
inertia is entered by hand. The original LQR tracks the new reference, and the
reference limits still apply.

| parameter | value | role |
|---|---|---|
| `heading_gain` k | 0.8 1/s | heading error to desired yaw rate |
| `rest_speed_m_s` | 0.02 | below this task speed the free-shell reference is frozen (stored momentum stays in the shell) |
| `free_target_cap_rad_s` | 3.5 | margin below the 4 rad/s reference limit |
| `fade_start_m` / `fade_end_m` | 0.016 / 0.026 | off within 16 mm of the gap, full beyond 26 mm, so a spinning free shell is not driven into touchdown |
| `min_axis_z` | 0.12 | inactive when the shell axis is nearly horizontal |

The layer acts only on a single spherical support; belt caps and rims are left
to the original controller.

### New layer 2: shell traction guard (`cap_switch.py`, `SlipGuardMixin`)

A shell that rolls without slip must spin at the rate that zeroes the
tangential velocity of its material point at the contact. That rate follows from
the full state through the shell Jacobian at the geometric contact. If the
shell's speed deviates from it by more than 2 rad/s, the shell is no longer
rolling on the ground: it has lifted off, moved onto a belt, or is slipping.

The loaded-shell LQR gain is tuned for the whole robot's reflected inertia,
about 20× the free shell's, and would drive such a shell unstable. The guard
replaces that shell's torque with a gentle pull back toward the
rolling-consistent rate, `-0.05 N m s/rad * deviation`, clipped to the input
bound. A shell that is rolling (deviation near zero) is not touched. The guard
uses no load sensing.

### New layer 3: slope-graze avoidance (`heading_mode='graze'`)

On a slope steeper than 5°, the layer measures the cap-grazing angle
`asin(|n · fork_y|)`. While that angle exceeds 10° (with 1° hysteresis), the
heading reference turns toward the fall line at 0.06 rad/s, just far enough that
the contact can no longer skim the 15.47° cap edge. Otherwise it holds the
heading.

## How the layers were found

Observations are listed first; hypotheses are labelled as such.

1. **Heading.**
   - *Observation:* yaw was effectively uncontrolled. The upstream flat gain
     library weights heading at 0.01, and across the configurations compared
     earlier the median net heading change was 19–168°.
   - *Hypothesis:* heading error turns lateral travel into shaft rotation,
     which walks the contact latitude toward the equatorial gap or a pole, so
     gap and rim events become more frequent.
   - *Result, heading hold v1 (no rest freeze, no cap):* lower RMS than the
     original (12/2 pairs) but 5 stops instead of 3.
   - *Observation in v1:* gap crossings and double-rim contacts keep injecting
     angular momentum, and the free shell is a store of limited capacity. Once
     it saturated, the disturbance went into tilt, and the run ended
     unsettled.
   - *v2:* freezing the heading law at rest and capping the target at 3.5 rad/s
     cut the stops from 5 to 2.
2. **bank_circle falls.** This is an instrumented, bit-identical re-run of
   bank_circle s7.
   - *Observation:* on the 6° side slope, the balance lean plus the ground tilt
     put the ground normal about 14° out of the plane in which the shell axis
     turns. The contact can therefore only graze the 15.47° cap edge, and it
     alternates physically between shell and belt, with short lift-offs.
   - *Observation:* the memoryless ±1° blend then flips the feedback law every
     few tens of ms:
     - the shell law drives an unloaded shell (rate error reaches 13 rad/s in 60 ms);
     - the belt law saturates the shaft (−7 N m requested against a 1.5 N m bound).
   - *Hypothesis A (rejected):* the switching rule causes the fall. Hysteresis
     or filtering made falls more frequent (table below), so the switching was
     a symptom.
   - *Hypothesis B (partly supported):* the loaded-shell gain acting on a shell
     that has left the ground destabilizes the wheel. This led to the traction
     guard. In the ablation it raised passes from 10 to 14 and paired wins
     against hardware from 12/6 to 16/2. It did not change the number of bank
     stops: 2 before and 2 after, on different seeds.
   - *Hypothesis C (partly supported):* removing the grazing geometry removes
     the remaining falls. This led to graze avoidance. It removes one net stop
     but costs bank tracking accuracy (see [Regressions](#regressions-and-open-problems)).

## Rejected and superseded candidates

There were two screens:

- **20-job ablation:** the same harness on rough_figure8, rough_side_to_side,
  bank_circle and hills_eight_directions, seeds 7/1/2/3/4. Its reference is the
  original DH preview: 17/20 completed, 3 stops, 11/20 passed, 28.9 mm.
- **Bank screen:** bank_circle seeds 7/1/2/3/4 only, run through the same
  runner path but not archived as a campaign. Its reference is heading v2 with
  2/5 stops.

| candidate | change | evidence | decision |
|---|---|---|---|
| Side fix | Outside the rim band, the preview side no longer moves the rolling reference off the loaded shell | Ablation: 16/20 completed, 4 stops, 9/20 passed, 29.5 mm; RMS lower/higher than original 6/7 | rejected |
| Incoming-part synchronization | upstream `ContactSynchronizer` prepares the incoming shell/belt at the gap and caps | Ablation: 19/20, 1 stop, 11/20, 35.8 mm; RMS lower/higher than hardware 6/13 | rejected, not ported |
| Unloaded-shell brake | a geometrically unloaded shell above the cap gets only a braking torque | Ablation: 17/20, 3 stops, 11/20, 28.4 mm; RMS identical to the original in all but 2 jobs (1 lower, 1 higher) | rejected (no effect) |
| All three together | | Ablation: 18/20, 2 stops, 10/20, 30.7 mm | rejected |
| Heading hold v1 | layer 1 without rest freeze and cap | Ablation: 15/20, 5 stops, 11/20, 16.5 mm; RMS lower/higher than original 12/2 | superseded by v2 |
| Tangent heading | fork y axis follows the task velocity | Ablation: 18/20, 2 stops, 9/20, 45.8 mm; RMS lower/higher than original 6/10 | rejected |
| Shell/belt hysteresis ±1° / belt-biased (+0.5°, +2°) | discrete blend mode with memory | Bank screen: 5/5 stops for both | rejected |
| Low-pass blend weight (0.1 s) | | Bank screen: 4/5 stops | rejected |
| Wider blend band ±3° | | Bank screen: 2/5 stops | no gain, not adopted |
| Full fall-line turn, 0.12 rad/s | fork x axis onto the fall line on any slope steeper than 5° | Bank screen: 1/5 stops, but moving RMS 57–73 mm (fails the RMS gate on every completed seed) | rejected |
| Graze turn at 0.12 rad/s | layer 3, faster | Bank screen: 1/5 stops, but RMS 56–61 mm (fails the RMS gate on every completed seed) | replaced by 0.06 rad/s |
| Fall-line turn at 0.06 rad/s, with or without traction guard | | Bank screen: 2/5 stops in both cases | not adopted |

The adopted layers, in the same 20-job ablation:

| configuration | completed | stops | passed | moving RMS median | vs original: lower/higher (p) | vs hardware: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|
| Heading v2 | 18/20 | 2 | 10/20 | 20.5 mm | 13/4 (0.049) | 12/6 (0.238) |
| v2 + traction guard | 18/20 | 2 | 14/20 | 18.5 mm | 14/2 (0.004) | 16/2 (0.001) |
| v2 + traction + graze avoidance (**DHP-01**) | 19/20 | 1 | 15/20 | 23.3 mm | 13/3 (0.021) | 15/4 (0.019) |

Graze avoidance was kept because it reduces physical stops. It is the
least-supported layer:

- On bank_circle it trades tracking for completion. Seeds 1 and 4 now complete,
  but seed 2 newly stops.
- The full benchmark ran only the three-layer candidate. Whether v2 + traction
  alone is better over the full ensemble is untested.

## Protocol

- **Harness:** the repository's unchanged `run_offroad` loop, `mobility.CASES`
  terrains and paths, `mobility.evaluate` gates and `save_run` layout.
  Simulator: MuJoCo 3.16. Runtime: upstream `5d96001`, whose `src/` and
  `config/` are identical to `ae8293a`, the base of this branch.
- **Jobs:**
  - all 10 cases on terrain seeds 7/1/2/3/4, at start phase +0.30 rad;
  - flat_circle counted once, which gives 46 distinct jobs;
  - two extra start phases (−1.00 and +0.90 rad) on rough_figure8 seed 7.
- **Relation to the upstream robustness suite:** that suite uses seeds 7/23/41
  and start phases 0.30/0.90/2.20/−1.00. This ensemble is **not** that suite;
  seed 7 is the only shared seed.
- **Statistics:**
  - The primary comparison is paired moving RMS over jobs that both arms
    completed, with a two-sided exact sign test. That test is a small-sample
    screen, not proof.
  - Pass counts are reported with the failing gates.
- **Noise floor:**
  - An earlier check in the TheSphere repository ran a controller that is
    mathematically equivalent to native: identical commands at identical
    states over 8,001 steps, position difference 1e-16 m.
  - In closed loop it still diverged by up to 23 mm and flipped 2 of 4
    scenarios between pass and fail. Moving RMS changed by at most 0.54 mm.
  - Pass or fail on a single run is therefore not a stable endpoint here;
    moving RMS is.
- **Compute:** compute time is measured but not injected into the physics; the
  control period is 5 ms. The table gives per-command wall time on the
  development machine, in Python:

  | arm | mean (median over runs) | p95 (median over runs) | worst single command |
  |---|---:|---:|---:|
  | native hardware | 0.91 ms | 1.08 ms | 17.9 ms |
  | original DH preview | 0.72 ms | 0.96 ms | 26.1 ms |
  | DHP-01 | 0.79 ms | 1.19 ms | 23.4 ms |

## Results

The figure shows every run, per case and per seed:

![Full benchmark by case and seed](full_benchmark_by_seed.png)

Per case (5 seeds; flat_circle 1):

| case | hardware: passed, stops, RMS | original DH preview | DHP-01 |
|---|---|---|---|
| flat_circle | 1/1, 0, 17 mm | 1/1, 0, 31 mm | 0/1, 0, 9 mm |
| hills_circle_ccw | 4/5, 0, 18 mm | 4/5, 0, 19 mm | 3/5, 0, 15 mm |
| hills_circle_cw | 4/5, 0, 19 mm | 2/5, 0, 33 mm | 5/5, 0, 17 mm |
| rough_figure8 | 5/5, 0, 21 mm | 3/5, 0, 27 mm | 4/5, 0, 18 mm |
| rough_side_to_side | 4/5, 0, 31 mm | 2/5, 0, 40 mm | 5/5, 0, 11 mm |
| bank_circle | 3/5, 0, 24 mm | 3/5, 2, 26 mm | 2/5, 1, 44 mm |
| bumps_square | 5/5, 0, 20 mm | 2/5, 0, 27 mm | 4/5, 0, 13 mm |
| slick_figure8 | 4/5, 0, 20 mm | 1/5, 3, 34 mm | 4/5, 1, 15 mm |
| hills_eight_directions | 2/5, 0, 53 mm | 3/5, 1, 37 mm | 4/5, 0, 23 mm |
| pushed_circle | 3/5, 0, 18 mm | 5/5, 0, 20 mm | 5/5, 0, 13 mm |

Failing gates, all +0.30 jobs (the extra phases are listed under
[Regressions](#regressions-and-open-problems)):

- **Native (11):**
  - `settled` only, in 8 runs: bank s1/s4, hills_circle_ccw s2, hills_circle_cw s2,
    pushed s4/s7, rough_side_to_side s1, slick s7. All 8 fail only on residual
    yaw rate.
  - Tracking gates on hills_eight_directions s2/s4/s7.
- **DHP-01 (10):**
  - Physical stops: bank s2 and slick s2 (tilt exceeded 70°).
  - `settled` only, in 5 runs: bumps s3, hills_circle_ccw s3/s4, hills_eight_directions s1, rough_figure8 s4.
  - `final`, `closure` and `settled`: flat s7 and bank s1.
  - `p95`: bank s4.

## Regressions and open problems

1. **End-of-run rocking across the equatorial gap.** This is the new main
   failure mode.
   - *Observation:* the count covers the 48 distinct jobs including the two
     extra phases. In the last second, 7 of the 46 completed DHP-01 runs exceed
     the settle limits in tilt, speed or attitude: attitude 2.5–4.6°, speed up
     to 0.33 m/s, tilt rate up to 1.65 rad/s.
     - The seven runs: bumps s3, flat s7, hills_circle_ccw s3/s4,
       hills_eight_directions s1, rough_figure8 s4, rough_figure8 s7 at −1.00.
     - The same count is 0 of 48 completed runs for native and 3 of 42 for the
       original DH preview.
   - *Observation:* the heading law removed most yaw-only settle failures (9 for
     the original, 1 for DHP-01). The rocking is a different failure.
   - *Observation:* in all seven runs, after the reference stops, the dominant
     solver-measured support alternates between shell A and shell B (2 to 11
     changes). No input is at its bound. Native stays on one support in every
     one of these jobs. The three calm DHP-01 runs checked for comparison stay
     on one shell.
   - *Hypothesis, untested:* the wheel comes to rest with the contact inside the
     16 mm preview band, and the preview and inner controller then sustain a
     limit cycle across the gap.
   - *Candidate next step:* hold a single-support rest pose at least 16 mm from
     the gap, then rerun these seven jobs and the full ensemble.
2. **bank_circle remains the weakest case.**
   - Median RMS is 44 mm against native's 24 mm; s2 stops during the turn;
     s1 and s4 fail.
   - *Hypothesis:* graze avoidance turns the platform while tracking.
     Separately, upstream documents that the unloaded shell's roll reaction
     helps hold a side slope (comments above `LQR_WEIGHTS` in
     `offroad_control.py`). The heading law re-purposes that shell's speed
     reference and may weaken that help. Neither hypothesis is isolated.
3. **Start-phase sensitivity.** rough_figure8 s7 fails at −1.00 (`settled`,
   29.5 mm) and at +0.90 (`p95`, 49.7 mm). Native and the original pass both.
   Only one seed was run at the extra phases.
4. **Known defect kept.** Inside the 10–16 mm sphere band, a preview side
   opposite to the loaded shell builds the rolling reference on the airborne
   shell and asks the loaded shell to stop.
   - In the original DH preview this happened in 13 of 217 band decisions.
   - Correcting it alone (the side fix above) did not help, so DHP-01 keeps
     the original allocation.
5. **slick_figure8 s2 stops** in both DH-preview arms. It has not been
   diagnosed.
6. **Information and evidence limits.** See
   [Information boundary](#information-boundary): one simulator, one plant
   model, five seeds, and no hardware.

## Relation to upstream mechanisms

| upstream | DHP-01 |
|---|---|
| `OffroadParams(heading_reference='fall_line')` with `heading_actuation='shells'`: an unloaded-shell reaction **torque** steers the heading onto the sensed fall line. It is off by default and was evaluated in the Mars-yard yaw study. | Layer 1 acts on the same physical lever, the unloaded shell about a shared axis. It sets that shell's **speed reference** from the mass-matrix yaw row, so the LQR does not cancel it. A full fall-line turn was screened and rejected; only the graze-triggered slow turn is kept. |
| `_fade_when_unloaded`: below `unload_fraction` of the filtered **estimated load**, feedback torques fade and the drives are damped toward their rolling reference. | Layer 2 has the same intent, which is not to drive a shell that is off the ground. It triggers on **kinematic** inconsistency of the shell rate from the full state, per shell, without a load estimate. |
| The `flat` gain library weights heading at 0.01, so yaw is nearly free. | The DH-model LQR uses a yaw-rate weight of 2, and layer 1 adds heading hold. |

## Code layout and use

```text
src/spherical_wheel/dh_preview/
  __init__.py            entry points: DHPreviewOffroadController, bound_controller, DEFAULT_SETTINGS, RUN_PARAMS
  controller.py          drop-in for OffroadController inside run_offroad; DEFAULT_SETTINGS = DHP-01
  heading_control.py     * layer 1 and layer 3 (HeadingMixin)
  cap_switch.py          * layer 2 (SlipGuardMixin); the CapSwitchMixin blend variants are kept as
                           rejected research code; cap_preview_variant composes the controller
  dh_preview_policy.py   120 ms DH-FK preview and 100 ms commitment
  damped_capture_sampling.py, regulated_capture_sampling.py, velocity_capture_sampling.py,
  phase_capture_sampling.py, model_based_sampling.py     rolling-reference allocation and capture model
  tracking_gap_control.py, offroad_gap_control.py, gap_control.py   gap/rim control, gravity feedforward
  fire_test_controller.py, dh_blend.py                   DH adapters, shell/belt blend, yaw-align supervisor
  balance_lqr.py, dynamics.py, kinematics.py             analytic DH-model LQR
  contact_pipeline.py, dh_support_estimation.py          geometric support and DH frames
  ground_estimate.py     map-free ground source: native hardware-mode estimate (added in DHP-02)
scripts/run-dh-preview-mobility.py   MuJoCo mobility cases: native hardware vs DH preview (map / no map)
scripts/run-dh-preview-replicas.py   roundoff-scale replicas (added in DHP-02)
scripts/compare-dh-preview-arms.py   arm comparison over a seed ensemble (added in DHP-02)
tests/test_dh_preview_controller.py  interface/behaviour tests (6 in DHP-01, 8 after DHP-02)
```

The ported modules keep their original names, so some module docstrings cite
TheSphere campaign paths (`outputs/...`). Those directories are not part of
this repository; the compact evidence is here.

`run_offroad` builds `OffroadController` itself. The runner rebinds that name,
in a private copy of the function's globals, to the path-bound DH-preview
class, so no repository module is modified. From the repository root, in the
MuJoCo environment:

```bash
# showcase seed 7, all cases
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --output results/dh_preview/showcase
# the five-seed ensemble of this entry (+0.30 rad)
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --seeds 7 1 2 3 4 --workers 8 --output results/dh_preview/seeds
# the two extra start phases
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --cases rough_figure8 --seeds 7 --phases -1 .9 --output results/dh_preview/phases
python -m pytest tests/test_dh_preview_controller.py
```

## Port verification and tests

- **Bit-identity:** the branch runner re-ran six archived jobs and compared all
  31 logged double-precision arrays with the TheSphere full-benchmark rollouts.
  All six are bit-identical with single-threaded BLAS, which is how the
  campaigns ran and what the runner now sets. Multi-threaded OpenBLAS changes
  the roundoff (see DHP-02). In DHP-02 the runner also reproduced all 96 runs
  (48 jobs × native and DHP-01) to the archive's exact summary metrics.
  - Five were DH-preview jobs: bank s7, rough_side_to_side s7,
    hills_eight_directions s1, slick s2 (which stops) and flat s7.
  - One was a hardware job: bank s7.
- **`tests/test_dh_preview_controller.py`:** 6 tests, all passing. They check:
  - the default settings;
  - that control never reads solver forces, and that commands stay within bounds;
  - that the traction guard leaves a rolling shell alone and pulls back a spinning one;
  - the sign of the heading law, checked against the mass matrix;
  - that graze avoidance stays put on level ground and turns toward the fall line on the bank.

  These tests check declared behaviour, not performance.
- **Full repository suite on this branch, with pytest:** 699 passed and 9
  skipped. The skips are `osqp` missing (2) and Gazebo or the Mars yard not
  available (7).

## Provenance

The campaigns ran in the TheSphere research repository against the pinned
upstream runtime, from these campaign directories:

- `outputs/seed_ensemble_5d96001_20261128`
- `outputs/heading_variants_20261128` and `outputs/heading_variants_v2_20261128`
- `outputs/bank_fix_variants_20261128`
- `outputs/dh_preview_variants_20261128`
- `outputs/full_benchmark_20261128`

Their protocol, completion and result files are SHA-256 hashed in
[manifest.json](manifest.json). The rollouts (NPZ) and comparison videos remain
local to that repository. The source under `src/spherical_wheel/dh_preview/` is
a later port of the tested source; the bit-identity check above ties the two
together for the listed jobs only.
