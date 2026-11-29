# DHP-02: the DH-preview controller without a terrain map

Status: **implemented as an opt-in mode (`ground='native_estimate'`), run on the
DHP-01 MuJoCo ensemble and analyzed. Without the map, the DH-preview controller
no longer tracks better than native, and it is still less robust. The default
is unchanged. The DHP-01 result is kept, but its gain over native depends on
the terrain map.**

The robot cannot know the terrain in advance, so a controller that reads a
terrain map is not a deployable candidate. This entry removes the map and
measures what is left.

- [Three-arm comparison: every run](results/comparison.md) · [data](results/comparison.json)
- [slick_figure8 replicas](results/slick_replicas.md) · [oracle-normal diagnostic](results/oracle_normal.md) · [manifest](manifest.json)
- Code: [ground_estimate.py](../../../../src/spherical_wheel/dh_preview/ground_estimate.py),
  runner [run-dh-preview-mobility.py](../../../../scripts/run-dh-preview-mobility.py) (`--arms dh_preview_estimate`),
  [run-dh-preview-replicas.py](../../../../scripts/run-dh-preview-replicas.py),
  [compare-dh-preview-arms.py](../../../../scripts/compare-dh-preview-arms.py)

## Result in plain words

The benchmark is the DHP-01 one: 46 distinct mobility jobs (10 cases, terrain
seeds 7/1/2/3/4, start phase +0.30 rad, original gates). All three arms were run
by the same runner from the same commit.

| arm | ground information | completed | physical stops | passed | moving RMS median | paired RMS vs native: lower/higher (p) | vs DHP-01 |
|---|---|---:|---:|---:|---:|---|---|
| native `hardware` | own observer estimate | 46/46 | 0 | 35/46 | 20.3 mm | n/a | 11/33 (0.0013) |
| DHP-01 | terrain map | 44/46 | 2 | 36/46 | 17.5 mm | 33/11 (0.0013) | n/a |
| **DHP-02** | **native's observer estimate, no map** | 41/46 | 5 | 32/46 | 22.6 mm | **23/18 (0.53)** | 13/27 (0.038) |

The findings:

- **With the same information as native, the DH-preview controller tracks
  about as well as native, not better.** The paired split is 23/18, and the
  median is 22.6 mm against 20.3 mm. The map was worth a modest tracking gain
  (13/27 against DHP-01, p = 0.038).
- **The extra physical stops are not caused by removing the map.** Most of
  them are on slick_figure8 (4 of 5 seeds; DHP-01 stopped on 1). Under
  roundoff-scale replicas, slick falls in about a third of runs for the
  DH-preview controller **with or without the map** (8 of 25 runs and 9 of 25),
  and never for native (0 of 25). See [below](#is-the-slick-loss-caused-by-removing-the-map).
- **The end-of-run rocking across the equatorial gap remains:** 6 of 43
  completed map-free runs, against 0 of 48 for native.
- **This is the best case for the estimator.** The simulation gives it the
  exact state and an exact model. In that setting its normal is almost perfect:
  median error 0.015°, worst run p95 1.1°. Real sensor noise, bias and model
  error are not modelled.

## What DHP-01 took from the map

- **The ground normal at the current support**, every command
  (`terrain_normal`, the map point closest to the wheel centre). Everything
  downstream used it:
  - support geometry: which shell, distance from the gap, sphere/rim/belt region;
  - the balance reference and the gravity feedforward;
  - the preview's rim side;
  - the heading and graze layers, and the traction guard.
- **At the equatorial rims, the centre's distance to the map.** It decided which
  rim edges touch, and served as the airborne check of the gravity feedforward.
- **A copy of the map in the private prediction clone** (its floor pose). With
  sampling disabled, the clone is never stepped.
- **It never looked ahead in the map.** The 120 ms preview is robot kinematics
  at constant velocity, holding the current local normal.

## Change (opt-in; map mode unchanged)

- `DHPreviewOffroadController(..., ground='native_estimate')`, run with
  `run_params('native_estimate')` (mode `hardware`). `run_offroad` then hands it
  the `StateMirror`, exactly as it does for native hardware mode:
  - the mirror carries the robot's state and applied inputs only;
  - its contacts are disabled, and `terrain` and `ground` are `None`;
  - any missed map read therefore fails loudly instead of leaking.
- `NativeGroundEstimate` (ground_estimate.py) supplies the normal from the
  native hardware-mode estimator objects, run unchanged:
  - `MomentumObserver`, `SupportLocator` and `ContactEstimator`, taken from a
    private `OffroadController(mode='hardware')` on the same mirror;
  - that controller's command is never computed;
  - a test shows the wrapper reproduces native's own normal and load estimate
    bit for bit, in native's closed loop, over 1.5 s on the bank.
- **Rim clearance:** the ground plane passes through the lowest rim point,
  i.e. contact is assumed. **Airborne** means the estimator's own load decision
  (observed load below 5% of weight).
- **Prediction clone:** `MapFreePredictionPlant`, with no terrain and contacts
  disabled; it is never integrated.
- **A test asserts no map reads:** map-free control never calls
  `Terrain.closest_point`, `Terrain.evaluate` or `mj_contactForce`.
- **Test counts:** `tests/test_dh_preview_controller.py` has 8 tests, all
  passing. The full repository suite on this branch, with pytest, gives 701
  passed and 9 skipped (`osqp`/Gazebo not installed).
- **Map mode is unchanged:**
  - after the refactor, the six archived port-check jobs are bit-identical in
    all 31 logged arrays;
  - all 96 reference runs (48 jobs × native and DHP-01) reproduce the archived
    TheSphere campaign's summary metrics exactly.

## Results

Per case (5 seeds; flat_circle 1):

| case | native | DHP-01 (map) | DHP-02 (no map) |
|---|---|---|---|
| bank_circle | 3/5, 0 stops, 24 mm | 2/5, 1 stop, 44 mm | 3/5, 1 stop, 37 mm |
| bumps_square | 5/5, 0, 20 mm | 4/5, 0, 13 mm | 4/5, 0, 15 mm |
| flat_circle | 1/1, 0, 17 mm | 0/1, 0, 9 mm | 0/1, 0, 28 mm |
| hills_circle_ccw | 4/5, 0, 18 mm | 3/5, 0, 15 mm | 4/5, 0, 16 mm |
| hills_circle_cw | 4/5, 0, 19 mm | 5/5, 0, 17 mm | 5/5, 0, 22 mm |
| hills_eight_directions | 2/5, 0, 53 mm | 4/5, 0, 23 mm | 3/5, 0, 29 mm |
| pushed_circle | 3/5, 0, 18 mm | 5/5, 0, 13 mm | 4/5, 0, 18 mm |
| rough_figure8 | 5/5, 0, 21 mm | 4/5, 0, 18 mm | 4/5, 0, 24 mm |
| rough_side_to_side | 4/5, 0, 31 mm | 5/5, 0, 11 mm | 4/5, 0, 10 mm |
| slick_figure8 | 4/5, 0, 20 mm | 4/5, 1, 15 mm | 1/5, 4, 9 mm |

- **Extra start phases** (rough_figure8 s7): native passes both (21.9 and
  21.4 mm). DHP-01 fails both (29.5 and 49.7 mm). DHP-02 passes both (26.8 and
  30.0 mm).
- **End of run, last 1 s against the settle limits** (completed runs):

  | arm | outside the tilt/speed/attitude limits | yaw rate only |
  |---|---:|---:|
  | native | 0 of 48 | 9 |
  | DHP-01 | 7 of 46 | 1 |
  | DHP-02 | 6 of 43 | 3 |

- **Normal used against the true ground normal** (evaluation only):

  | arm | median of run medians | worst run p95 | worst sample |
  |---|---:|---:|---:|
  | native's own estimate | 0.018° | 4.7° | 5.1° |
  | DHP-02 | 0.015° | 1.1° | 6.2° |

## Is the slick loss caused by removing the map?

### Roundoff-scale replicas

Each slick_figure8 seed was run four more times per arm, at start phase
0.30 + k·1e-9 rad (k = 1..4), with nothing else changed:

| arm | stops in 20 replicas | passed | stops incl. the unperturbed runs |
|---|---:|---:|---:|
| native | 0 | 18 | 0 of 25 |
| DHP-01 (map) | 7 | 11 | 8 of 25 |
| DHP-02 (no map) | 5 | 15 | 9 of 25 |

The falls cluster 37–41 s into the run, at the same part of the figure-eight,
for both DH arms. With the map or without it, the DH-preview controller falls
on slick ground about a third of the time. The 1 versus 4 stops in the single
ensemble run was mostly chance.

### Oracle-normal diagnostic

This diagnostic is evaluation only: the map-free controller runs with the true
ground normal in place of the estimate, or with only its shell-axis component
replaced.

| job | true normal | true axial component only |
|---|---|---|
| slick s2 | stop | stop |
| slick s3 | pass | stop |
| slick s4 | stop | completes, fails `settled` |
| slick s7 | stop | stop |
| bank s4 | completes, fails `p95` | pass |

The falls persist with the true normal, so normal-estimate error is not their
main cause.

### Noise floor

The first map-free ensemble ran with multi-threaded OpenBLAS (see
[Setup errors and corrections](#setup-errors-and-corrections)). It differs from
the deterministic run only by roundoff, yet the two disagree in many places:

- completed runs: 43 against 41 (slick s2 and s4 flip);
- 11 of 48 pass/fail outcomes flip;
- each job's RMS moves by a median of 1.6 mm.

Single-run outcomes on this benchmark are therefore not evidence. Paired RMS
over many jobs, and replica rates, are.

## What this establishes and what remains uncertain

- *Established, in this benchmark:* DHP-01's tracking gain over native came
  with the terrain map. With native's own information, DHP-02 is
  indistinguishable from native in paired tracking. It is less robust than
  native on slick ground, with or without the map, and it still rocks at the
  end of some runs.
- *Not established:* behaviour with real sensors. Both arms here use exact
  state and an exact observer model. The estimate quality reported above is
  an upper bound, and no noise, bias, delay or model-error test was run.
- *Not established:* the mechanism of the slick falls. They are not mainly
  normal-estimate error, and they are not removal of the map.

## Decision and next hypothesis

- Under the no-map constraint, the DH-preview controller is **not** a candidate
  to replace native: it ties on tracking and loses on robustness. Keep it opt-in
  and experimental.
- Keep the DHP-01 record, labelled as map-dependent.
- *Proposed, not run:*
  - **Heading hold for native.** The heading-hold law (unloaded-shell speed
    reference from the mass-matrix yaw row) needs no map. Add it to the native
    controller as an opt-in and test it on the same ensemble with replicas.
    Motivation: native's 9 yaw-rate-only settle failures, against 1–3 for the
    DH arms.
  - **Sensor test.** Any hardware-facing claim needs a sensor-noise and
    model-error test of the estimator first.

## Setup errors and corrections

- **The first map-free ensemble was not bit-reproducible.** It ran with
  multi-threaded OpenBLAS because the branch runner did not pin BLAS threads,
  whereas the TheSphere campaign launchers all set
  `OPENBLAS_NUM_THREADS=1`. Multi-threading changes the DH controller's matrix
  roundoff: the difference starts below 1e-6 N m at the second command, and the
  closed loop then diverges.
  - That run is kept locally as superseded, and is used above only as a
    noise-floor measurement.
  - The runner now sets single-threaded BLAS before numpy loads.
- **The first post-refactor port check failed for the same reason**, not
  because of the refactor. With single-threaded BLAS it is bit-identical.
- **One oracle-diagnostic rerun was contaminated.** That rerun used 5 workers
  for 10 jobs. A worker that ran a second job stacked its patched estimate on
  the first job's patch, which still referred to the first job's plant.
  - The `oracle_normal` mode overrides the normal last, so it was unaffected:
    its results are identical in every run.
  - The `oracle_axial` mode was corrupted.
  - Fix: the script now always subclasses the original class and runs one job
    per process. The fixed rerun reproduces the first, uncontaminated run
    (10 workers for 10 jobs) exactly, and that run is the one tabulated above.

## Compute

Wall time per command, measured on an idle development machine in a single
Python process. It covers 3 jobs (bank s7, rough_figure8 s7,
hills_eight_directions s1), 31,203 commands per arm:

| arm | mean | p95 | worst |
|---|---:|---:|---:|
| native | 0.52 ms | 0.60 ms | 1.0 ms |
| DHP-01 | 0.49 ms | 0.68 ms | 69.6 ms |
| DHP-02 | 0.52 ms | 0.68 ms | 42.9 ms |

The DH worst cases were isolated. A rerun of bank s7 had no command over 5 ms
except the first one (6.0 ms, one-time setup) in map mode, and a 2.0 ms maximum
map-free. This is not a real-time guarantee.

## Reproduction

From the repository root, in the MuJoCo environment. Pass
`--design-cache <control_schedule.npz>` to reuse a gain library.

```bash
CASES="hills_circle_ccw hills_circle_cw rough_figure8 rough_side_to_side bank_circle bumps_square slick_figure8 hills_eight_directions pushed_circle"
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --arms hardware dh_preview dh_preview_estimate \
    --cases $CASES --seeds 7 1 2 3 4 --workers 8 --output results/dh_preview/dhp02_all_seeds
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --arms hardware dh_preview dh_preview_estimate \
    --cases flat_circle --seeds 7 --output results/dh_preview/dhp02_all_flat
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --arms hardware dh_preview dh_preview_estimate \
    --cases rough_figure8 --seeds 7 --phases -1 .9 --output results/dh_preview/dhp02_all_phases
python scripts/compare-dh-preview-arms.py --runs results/dh_preview/dhp02_all_seeds results/dh_preview/dhp02_all_flat \
    results/dh_preview/dhp02_all_phases --arms hardware dh_preview dh_preview_estimate --output results/dh_preview/dhp02_comparison
MUJOCO_GL=egl python scripts/run-dh-preview-replicas.py --cases slick_figure8 --seeds 7 1 2 3 4 --replicas 4 \
    --workers 8 --output results/dh_preview/dhp02_replicas_slick
python -m pytest tests/test_dh_preview_controller.py
```

The archived evidence was produced as two runs per job group: the map-free arm
alone, then native and DHP-01 together. Each arm is computed independently, so
the results are the same.
