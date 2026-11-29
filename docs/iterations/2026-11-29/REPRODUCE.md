# Reproducing I-99–I-105

Run commands from the repository root. Use a new output directory for every
repeat. Do not overwrite a sealed run, regenerate its registration or describe
a current-source repeat as the historical experiment.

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
