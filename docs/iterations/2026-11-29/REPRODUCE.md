# Reproducing I-99–I-114

Run commands from the repository root. Use a new output directory for every
repeat. Do not overwrite a sealed run, regenerate its registration or describe
a current-source repeat as the historical experiment.

**Recorded simulator:** Gazebo Harmonic(gz-sim8.10.0), DART6.19.5 via
gz-physics7.5.0 with ODE collision. Older prose calling this backend Classic
is a label error; the sealed experiments and results are unchanged.

## I-114: broad native Mars poster tour

[Completed route, videos and evidence](mars-long-demonstration/README.md).
The accepted offline route is59.165503m across23.4×34.9m, southwest to NEplain,
with native PolylinePath37straightmoving legs/36zero-v/a referencecorners.
Cruise0.06m/s/start1s/ramp1.5s, initialyaw60.255119deg/shaft−1rad/freeheading;
fixed physicalstop1052.595s. Original LQR/momentumobserver/contactFF/120ms local
geometric preparation,0.6m/s live belts and0.3m/s design templates are retained.
Offline costmap/A* is a route-design helper, not an online robot map or planner.
Earlier12m and spline/rounding stages are rejected/superseded planning, not new
physical comparisons or hidden retries.

Restore `exact_sources.tar.gz` from the study docs
and the identified full local archive
`results/I114-Mars-long-demonstration-full-evidence-20261129.tar.gz` at original
repository-relative paths, with bound external inputs and the canonical
environment. The presentation ZIP omits dense raw arrays and is not a complete
environment. Source labels distinguish executed frozen bindings, historical
planning snapshots and later reading/curation code. Never overwrite a sealed
attempt or regenerate its historical registration.

Check source/input/setup bindings without starting physics:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/mars_long_demonstration_20261129/runner/run_case.py \
  --protocol results/mars_long_demonstration_20261129/protocol/frozen_stage01/protocol.json \
  --job mars_long_N --preflight-only
```

After actual physical closure, repeat numeric reductions into new outputs:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/mars_long_demonstration_20261129/evaluation/evaluate.py \
  --case results/mars_long_demonstration_20261129/campaign/mars_long_N \
  --output results/reproduce_i114_primary

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/mars_long_demonstration_20261129/verification/verify.py \
  --case results/mars_long_demonstration_20261129/campaign/mars_long_N \
  --output results/reproduce_i114_independent
```

Official geometric distance uses exact nativewaypoint segments with certified
KD-tree pruning; no fixed4097-sample approximation is used for this longroute.
Timed/phase-local errors and observed corridor/sectioncoverage are separate.
Nominalregions and close spatialprojections do not certify loadednativefeatures.
The legacy initial-axis cross/along summary is not curved/turning acceptance.
All12 application gates remain, including final2s FULLangular norm≤0.05rad/s.
Physical termination censors unavailable final windows; completion, validity,
pathcoverage and acceptance are different report fields.

Use the studyREADME command to attach safely after editor closure. The launch
records are under `runner/coordinator_launches/1796006898973056927/`; actual
coordinator exit, childexit, cleanup and campaignseal are required evidence.
The known-PID external RSS monitor lives outside campaignseal. New simulations
need a separately registered campaign; the historical attach command does not
authorize deleting a failed output or silently retrying a physical attempt.

## I-113: nine native demonstrations on flat, bank and Mars

[Fixed design, videos, trajectory plots and result](baseline-demonstration-suite/README.md).
The retained native LQR/observer/feedforward/120ms geometric preparation is
unchanged. Straight/S/eight share local shapes/time across terrains, one−1rad
shaft phase, free heading and0.6m/s live belt caps with0.3m/s design templates.
Mars uses its declared113deg frame/site and actual DEM, not a rotated/resampled
physical map. Do not compare this campaign to older rough-Mars trials as if
route, yaw, timing and starting phase were identical.

Study scripts are result-owned. Restore the exact source archive at original
repository-relative paths and full local archive
`results/I113-baseline-demonstrations-full-evidence-20261129.tar.gz`, including
bound external inputs, before running reductions. The compact evidence or
presentation ZIP alone cannot restore dense rollouts, generated models or the
canonical environment. Never regenerate a historical registration or overwrite
existing outputs. A fresh numerical reduction is not new physical evidence.

Check frozen source/input/native setup without new physics:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/baseline_demonstration_suite_20261129/runner/run_case.py \
  --protocol results/baseline_demonstration_suite_20261129/protocol/frozen_stage01/protocol.json \
  --job flat_straight_N --preflight-only
```

Repeat one group's official primary metrics into a fresh output:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/baseline_demonstration_suite_20261129/evaluation/evaluate.py \
  --campaign results/baseline_demonstration_suite_20261129/campaign \
  --route s --output results/reproduce_i113_s_primary
```

Official curved metrics recompute exact current-reference tangents/timed errors
and nearest4097-sample polyline distance from raw pose. The original native
summary's initial-axis along/cross fields are preserved provenance, not official
S/eight tracking. Nearest distance does not certify figure-eight branch order.

Qualified independent reduction uses the separately registered later metadata
wrapper, preserving the original straight-stage INVALID_EVIDENCE report:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/baseline_demonstration_suite_20261129/analysis/template_cap_binding.py \
  --campaign results/baseline_demonstration_suite_20261129/campaign \
  --route s --output results/reproduce_i113_s_independent
```

That wrapper distinguishes original0.3m/s generated template configurations
from0.6m/s live physical/mirror bounds; it changes no metric or criterion.
Its registration occurs after straight outcomes, before its corrected reads.
Original/corrected straight metrics and all78 arrays are exactly equal. Final
qualified historical groups are straight_stage02, s_stage01 and eight_stage01.

An interrupted editor can reattach to the durable existing batch using the
command in the study README. That command resumes valid closed jobs, does not
overwrite/retry an invalid attempt and should not be used to claim a new repeat.
Use a separately registered campaign/output for additional physical studies.

## I-112: conditional model validation, zero new Gazebo episodes

[Fixed design, completed result, PDF and reports](bank-model-validation/README.md).
Restore the exact root protocol source at original repository-relative paths,
plus the registered I109 native flat/bank inputs, controller and Gazebo XMLs,
meshes and canonical environment. The full local archive is
`results/I112-bank-model-validation-full-evidence-20261129.tar.gz`; the compact
reading ZIP alone is insufficient to restore dense arrays or the environment.
The source archive distinguishes executed source, earlier failed versions and
later comparison/explanation/curation source. Prior campaign archives remain
unchanged. These are private MuJoCo model forecasts, not new Gazebo trajectories.

Use producer registration **stage02**, root protocol frozen stage01, primary
stage01 and independent **stage02**. Producer stage01's campaign-relative seal
lookup fails before forecast execution and is retained; never regenerate it
over the historical registration. This checks bindings without loading native
numeric payloads or integrating a forecast:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_model_validation_20261129/prediction/run_predictions.py \
  --registration results/bank_model_validation_20261129/prediction/registered_stage02/registration.json \
  --preflight-only
```

To repeat only scoring on the closed predictions, use new output directories:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_model_validation_20261129/evaluation/evaluate.py \
  --predictions results/bank_model_validation_20261129/prediction/completed_stage01 \
  --output results/reproduce_i112_primary

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_model_validation_20261129/verification/verify.py \
  --predictions results/bank_model_validation_20261129/prediction/completed_stage01 \
  --prediction-seal results/bank_model_validation_20261129/prediction/completed_stage01/outputs_sealed.json \
  --output results/reproduce_i112_independent

.venv/bin/python results/bank_model_validation_20261129/verification/compare.py \
  --primary results/reproduce_i112_primary/report.json \
  --independent results/reproduce_i112_independent/report.json \
  --primary-series results/reproduce_i112_primary/signals.npz \
  --independent-series results/reproduce_i112_independent/signals.npz \
  --output results/reproduce_i112_comparison
```

No dynamics runs in these reducers; independent checks guard stepping and
contact-solving entrypoints. To repeat the private forecasts themselves,
replace `--preflight-only` in the first command with
`--run --output results/reproduce_i112_predictions`. This integrates a new
private model audit under the same conditions, not a new Gazebo controller
experiment. Point both reducers and `--prediction-seal` at that new output.
Never overwrite historical output directories or hide failed anchors.

Final findings are **stage03**, a separately registered explanation-only
wrapper over the frozen successful stage02 publication source. Stage01's
relative-path invocation failure and QA stage01's summary-key failure remain
preserved. Publication commands require absolute report/comparison/output
paths; the wrapper also uses a fixed source-registration stage directory,
so repeat publication only in a separately restored checkout with that later
stage absent. No model, metric, criterion or recorded trajectory changed.
Source PNG review and structural PDF checks are separate from PDF rasterization.

The existing EstimatedPlanePredictor is absent from native LQR's 120 ms
geometric preview and I111's C/P references. All four supplied-state model
conditions fail accuracy with complete coverage/integrity; this blocks using
that model for the proposed planner, not a claim to have diagnosed native's
tracking error or a reason to alter the momentum observer automatically.

## I-111: closed ideal-preview bank comparison

[Design, results, PDF and videos](coordinated-terrain-preview/README.md) preserve
exactly three new episodes, N/C/P. Restore the executed protocol source and its
registered dependencies at original repository-relative paths in a separate
checkout, plus the bound inputs and simulator environment. The source archive
distinguishes executed source from development/later analysis/curation source.
The dense archive is
`results/I111-coordinated-terrain-preview-full-evidence-20261129.tar.gz`.
It includes 42 external registered input files separately (old bank baseline,
gain data, validated meshes/plugins); it does not recreate the environment or
entire older campaigns. The reading ZIP alone is insufficient.

Use frozen protocol stage01, primary/independent/comparison completed stage01,
and full/focus media stage01. Do not rerun registration over closed folders.
This checks frozen bindings without a physical trajectory:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/coordinated_terrain_preview_20261129/runner/run_case.py \
  --protocol results/coordinated_terrain_preview_20261129/protocol/frozen_stage01/protocol.json \
  --job bank_N --preflight-only
```

Reduce saved recordings with the independent verifier first, then bind its
closed report into primary scoring. These commands do not simulate dynamics
and refuse existing output directories:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/coordinated_terrain_preview_20261129/verification/verify.py \
  --campaign results/coordinated_terrain_preview_20261129/campaign \
  --output results/reproduce_i111_independent

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/coordinated_terrain_preview_20261129/evaluation/evaluate.py \
  --campaign results/coordinated_terrain_preview_20261129/campaign \
  --verification-report results/reproduce_i111_independent/report.json \
  --output results/reproduce_i111_primary

.venv/bin/python results/coordinated_terrain_preview_20261129/verification/compare.py \
  --primary results/reproduce_i111_primary/report.json \
  --independent results/reproduce_i111_independent/report.json \
  --output results/reproduce_i111_comparison
```

For a separately authorized physical repeat, run serially with new directories:
N with `--run --output results/new_i111_campaign/bank_N`; then C with
`--native results/new_i111_campaign/bank_N --run --output results/new_i111_campaign/bank_C`;
then P with that same `--native` and
`--current results/new_i111_campaign/bank_C --run --output results/new_i111_campaign/bank_P`.
Use the matching `--job bank_N/bank_C/bank_P` and same protocol/environment
prefix above. Each new result must pass its own source/input and prefix checks.
Do not relabel a changed source/setting/gate as this historical comparison.

The later map-math supplement uses fixed registration/output paths: run its
`register` then `run` actions only in a separately restored checkout where
those supplement stages are absent. It is explicitly post-summary integrity
checking, not blind registration or a new physical test. Original 12 absolute
checks, both attitude-target views, full-platform rotation, and the additional
predeclared paired criteria remain unchanged. All three complete/pass absolute
checks; C/P are rejected for regressions relative to native.

## I-110: saved bank-entry diagnosis, no new physical episode

[Findings and evidence](bank-entry-diagnosis/README.md) reuse only the three
native I109 recordings. Restore the new audit source tree and its bound
dependencies at their original repository paths, plus original I109 inputs,
XML/meshes and environment. The original input archive remains
`results/I109-simple-terrain-handoff-full-evidence-20261129.tar.gz`;
the new `results/I110-bank-entry-diagnosis-full-evidence-20261129.tar.gz`
contains the new audit tree, not duplicate original trajectories/environment.
The source/curation manifests distinguish these scopes.

Use **physics registration stage02**, control/independent stage01 and final
findings stage02. Keep the registration-only seal self-lookup error and the
publication variable-shadowing failure as preserved earlier stages. Merely
extracting source archives under docs does not restore their import paths.

The following commands reduce existing data into fresh destinations; they
never step Gazebo or MuJoCo dynamics. Do not rerun `--register` over closed
registrations or overwrite historical outputs:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_entry_diagnosis_20261129/physics_audit/audit.py \
  --output results/reproduce_i110_physics

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_entry_diagnosis_20261129/control_audit/audit.py \
  --output results/reproduce_i110_control

.venv/bin/python results/bank_entry_diagnosis_20261129/verification/verify.py \
  --output results/reproduce_i110_independent
```

The independent comparison script intentionally binds the original completed
producer reports/arrays at their fixed registered paths. Repeating it into a
new output checks those closed reports; it does not automatically redirect to
the fresh reduction destinations above:

```bash
.venv/bin/python results/bank_entry_diagnosis_20261129/verification/compare.py \
  --output results/reproduce_i110_closed_comparison
```

Any source/settings/input change requires a new study registration. Contact
forces use all signed rows for Newton closure; pressure-only selection is a
separate diagnostic. Frame conventions, held-input timing and endpoint masks
must remain as registered. No old I109 acceptance gate is changed by I110.

## I-109: three controlled simple-terrain pairs

[Design, results and videos](simple-terrain-handoff/README.md) preserve six
closed episodes, the three exact geometry definitions and the initial design.
The new source archive preserves132registered source files, small bound input
metadata and separately labeled later analysis/display/curation source. Restore
registered paths in a separate checkout, with the original simulator environment
and bound inputs, including `generated/offroad/flat/control_schedule.npz`
(SHA256 `45ab9990aa3961d1202533acf51d5d8a9294eefe5a4c7e6cfde6aa0b3ac462c1`).
The compact reading evidence alone is not a complete runnable environment.

These commands check bindings and reduce the six already saved episodes:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/simple_terrain_handoff_20261129/runner/run_case.py \
  --protocol results/simple_terrain_handoff_20261129/protocol/frozen_stage01/protocol.json \
  --job flat_N --preflight-only

.venv/bin/python results/simple_terrain_handoff_20261129/evaluation/evaluate.py \
  --campaign results/simple_terrain_handoff_20261129/campaign \
  --output results/reproduce_i109_primary
```

The frozen independent verifier has a missing bare helper binding. Preserve
it unchanged and use the separately registered binding-only wrapper. Its
registration directory is fixed, so the following command is for a **separate
restored checkout in which `analysis/verification_binding_stage01` does not
already exist**, not for overwriting historical stages in this checkout:

```bash
.venv/bin/python results/simple_terrain_handoff_20261129/analysis/verify_binding.py \
  --campaign results/simple_terrain_handoff_20261129/campaign \
  --output results/reproduce_i109_independent
```

The wrapper supplies only the inherited `old.enabled_held_step` name. No
metric, threshold, tolerance, recording or physical controller changes. The
original failure and its synthetic contract remain in the evidence. The
display wrappers similarly correct units and Path/string API use without
changing poses or dynamics. Final findings are **stage02**; stage01 remains
preserved as its earlier reading version.

To create a **new** physical repeat, run serially with fresh destinations.
For example, repeat the flat pair, passing the newly recorded N to S0:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/simple_terrain_handoff_20261129/runner/run_case.py \
  --protocol results/simple_terrain_handoff_20261129/protocol/frozen_stage01/protocol.json \
  --job flat_N --run --output results/new_i109_campaign/flat_N

env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/simple_terrain_handoff_20261129/runner/run_case.py \
  --protocol results/simple_terrain_handoff_20261129/protocol/frozen_stage01/protocol.json \
  --job flat_S0 --native results/new_i109_campaign/flat_N \
  --run --output results/new_i109_campaign/flat_S0
```

Repeat the same declared job/directory names for `ramp_N/ramp_S0` and
`bank_N/bank_S0` to reduce a complete new six-case campaign. Do not tune or
relocate failed cases while calling them the registered comparison. The full
local archive is `results/I109-simple-terrain-handoff-full-evidence-20261129.tar.gz`;
its receipt binds all raw members. Source manifests distinguish executed
protocol source from later reading/helper source. Earlier I108 and Mars
campaigns remain separate.

## I-108: closed belt-handoff comparison

[Design, results, source and media](belt-handoff-continuity/README.md) preserve
one native/S pair. The exact archive uses `registered_executed_source/` for
the114frozen sources, `registered_input_metadata/` for small bound settings,
and a separately labeled later curator. Restore original paths in a separate
checkout plus the bound dense inputs and simulator environment. A compact
source archive is not the complete environment or the old I91 raw campaign.

These commands check bindings and reduce already recorded cases; they do not
start a new physical trajectory:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/belt_handoff_continuity_20261129/runner/run_case.py \
  --protocol results/belt_handoff_continuity_20261129/protocol/frozen_stage01/protocol.json \
  --job straight_m100_S --preflight-only

.venv/bin/python results/belt_handoff_continuity_20261129/evaluation/evaluate.py \
  --native results/belt_handoff_continuity_20261129/campaign/straight_m100_N \
  --candidate results/belt_handoff_continuity_20261129/campaign/straight_m100_S \
  --output results/reproduce_i108_primary

.venv/bin/python results/belt_handoff_continuity_20261129/verification/verify.py \
  --native results/belt_handoff_continuity_20261129/campaign/straight_m100_N \
  --candidate results/belt_handoff_continuity_20261129/campaign/straight_m100_S \
  --output results/reproduce_i108_independent
```

Use the final primary/independent stage03 registrations and media stage02;
earlier versions are retained prephysics metadata revisions. Do not replace
registrations or existing output folders. Source changes produce a new study.

## I-106/I-107: audits without new physics

The [gap-speed audit](gap-speed-hypothesis/README.md) and
[belt-speed audit](belt-speed-transition-audit/README.md) preserve separate
source/input registrations, exact source archives, numeric reports and plots.
Restore dense originals at their registered paths before reproduction. Neither
audit runs a new plant/controller/observer trajectory. Their individual README
commands use fresh output folders and retain failed setup stages separately.
I107's historical scripts use fixed stage-directory names; execute them only
in a separate restored checkout with those output stages absent. They refuse
existing destinations. Do not remove closed stages to make a repeat run.

The additional root check independently compares selected native speed,
command-component and support-load values against the sealed NPZs:

```bash
.venv/bin/python docs/iterations/2026-11-29/verify_gap_belt_followup.py \
  --output results/reproduce_i106_i107_root_checks
```

It binds source/data hashes before opening arrays and refuses an existing
destination. It is not independent full force reconstruction, a new physical
experiment or a full test-suite run. The first root report-row lookup failure,
corrected stage02 and final CLI-enabled stage03 are retained in
`gap-belt-followup-verification/`. Source archives from older studies remain
unchanged; no new video is generated by these saved-data audits.

## Inputs and environment

The tracked study folders contain compact evidence and `exact_sources.tar.gz`.
In I-99–I-103 archives, `physics/frozen_stageXX/source/` preserves repository-relative
registered source; `later_or_development/` is separately qualified analysis/display
or development source. I-104 instead uses `registered_intended_physics/` and
explicitly distinguishes its unexecuted stage01 from the later executed stage.
A frozen registration alone is not proof that physics ran. Inspect
`source_manifest.json` and the matching closed outcome before restoring anything.
Restore into a separate checkout, keeping the recorded directory paths. Merely
extracting the archive under the documentation folder will not make its Python
imports runnable. Original frozen input hashes still need to match.

The full local archives named in each study's `curation_receipt.json` contain
dense rollouts and closed source/protocol trees. They are separate from the
portable reading ZIPs and are not tracked by Git. New runs also depend on the
original I-91 and I-95 inputs. Their archive locations are:

- `results/baseline_trajectory_suite_20261128/curation/raw_evidence_stage01/i91_full_evidence.tar.gz`
- `results/I95-gap-and-deviation-full-evidence-20261128.tar.gz`
- `results/I99-coordinated-gap-recovery-full-evidence-20261129.tar.gz`

I-103/I-104 additionally bind the reused N/H or J outputs explicitly. A reading
ZIP alone is insufficient for exact-source reproduction. The archived scripts
and manifests describe the required paths; missing inputs should fail preflight,
not be replaced by a different baseline. The external simulator/build environment
is described in [GAZEBO.md](../../../GAZEBO.md). Source archives do not recreate
that environment automatically.

## Checks without new physics

This example validates I-99 H's preserved sources/inputs in the actual simulation
environment. `--preflight-only` does not run a physical trajectory:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/gap_coordinated_recovery_20261129/runner/run_case.py \
  --protocol results/gap_coordinated_recovery_20261129/protocol/frozen_stage02/protocol.json \
  --job eight_p090_H --preflight-only
```

To repeat the primary numeric reductions on the original saved data, use a
fresh destination. These do not launch Gazebo:

```bash
.venv/bin/python results/gap_coordinated_recovery_20261129/evaluation/evaluate.py \
  --native results/gap_coordinated_recovery_20261129/campaign/eight_p090_N \
  --gap results/gap_coordinated_recovery_20261129/campaign/eight_p090_G \
  --candidate results/gap_coordinated_recovery_20261129/campaign/eight_p090_H \
  --output results/reproduce_i99_primary

.venv/bin/python results/belt_transfer_response_20261129/evaluation/evaluate.py \
  --native results/belt_transfer_response_20261129/campaign/straight_m100_N \
  --candidate results/belt_transfer_response_20261129/campaign/straight_m100_Z \
  --output results/reproduce_i100_primary

.venv/bin/python results/reference_minimum_violation_20261129/evaluation/evaluate.py \
  --native results/reference_minimum_violation_20261129/campaign/straight_m100_N \
  --reference results/reference_minimum_violation_20261129/campaign/straight_m100_R \
  --candidate results/reference_minimum_violation_20261129/campaign/straight_m100_M \
  --output results/reproduce_i102_primary

.venv/bin/python results/goal_balance_release_20261129/evaluation/evaluate.py \
  --candidate results/goal_balance_release_20261129/campaign/eight_p090_J \
  --output results/reproduce_i103_primary
```

I-101 is two registered source/saved-state audits, with no physical episode.
Their scripts and original commands are preserved in
[its evidence/source archive](reference-scope-audit/README.md).
Read the [command-scope audit](reference-scope-audit/evidence/command_scope/completed_stage01/report.json)
and [independent state-scope audit](reference-scope-audit/evidence/state_scope/completed_stage01/report.json).
The independent reducers and registrations are preserved separately from the
primary reducers. Read the study's scope/coverage before comparing report keys.

For I-104, use **stage02**, which corrects a zero-physics parent-path failure.
Stage01 is preserved evidence of a setup error, not an executed trajectory.
The preflight command is:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/goal_heading_brake_20261129/runner/run_case.py \
  --protocol results/goal_heading_brake_20261129/protocol/frozen_stage02/protocol.json \
  --job eight_p090_K --preflight-only
```

After the K campaign is closed, repeat only its numeric evaluation with:

```bash
.venv/bin/python results/goal_heading_brake_20261129/evaluation/evaluate.py \
  --candidate results/goal_heading_brake_20261129/campaign_stage02/eight_p090_K \
  --output results/reproduce_i104_primary
```

The actual nonzero goal-heading ledger remains intact. Original free-heading
integrity and separately verified declared-goal-policy validity are different
report fields; all12 original performance thresholds remain unchanged.

For the completed I-105 L case, use its own stage01 protocol (the canonical
parent-path fix is already included). These commands check its source/input
bindings and repeat numeric scoring; they do not run new physics:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/goal_reaction_consistency_20261129/runner/run_case.py \
  --protocol results/goal_reaction_consistency_20261129/protocol/frozen_stage01/protocol.json \
  --job eight_p090_L --preflight-only

.venv/bin/python results/goal_reaction_consistency_20261129/evaluation/evaluate.py \
  --candidate results/goal_reaction_consistency_20261129/campaign/eight_p090_L \
  --output results/reproduce_i105_primary
```

I-105 intentionally reuses the closed I-104 baseline report/series and verifies
their exact hashes/windows/thresholds. Restore those inputs as well as the L
rollout; a fresh checkout alone cannot numerically reduce missing dense data.
The [plaintext policy snapshots](goal-reaction-consistency/evidence/analysis/reading_source_snapshots_stage02/)
are exact read-only learning copies, not an alternate runnable package layout.

## New physical repeats

After a successful preflight, this runs a **new** I-99 H episode, retaining the
sealed N/G comparators. The command is an example for an independently prepared
simulator workspace, not an additional completed result in these records:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/gap_coordinated_recovery_20261129/runner/run_case.py \
  --protocol results/gap_coordinated_recovery_20261129/protocol/frozen_stage02/protocol.json \
  --job eight_p090_H \
  --native results/gap_coordinated_recovery_20261129/campaign/eight_p090_N \
  --gap results/gap_coordinated_recovery_20261129/campaign/eight_p090_G \
  --run --output results/reproduce_i99_H
```

Use one detached durable simulator process at a time, with the preserved launch
and exit receipts. An interrupted process is not a completed scientific run.
The result-owned runners expose `--help`; their frozen protocols define exact
jobs/horizons/captures and source/input hashes. Changing a gate, model, source
or parameter creates a new iteration and requires a new record. Full route
completion, validity and performance acceptance remain separate.
