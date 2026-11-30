# I-114 native Mars long-route runner

This result-owned adapter retains I113's native command, truth-recording and
5 ms held-input instrumentation. Plant dynamics remain Gazebo Harmonic/DART
at 1 ms; MuJoCo supplies the measured-state mirror. The chosen route is fixed
from static geometry before new outcomes. Phase is -1 rad, heading is free,
original gain/template limits remain 0.3 m/s and live belt caps remain 0.6 m/s.
Exact simulated state and the existing momentum observer/contact feedforward/
120 ms current-plane geometric preparation supply the unchanged controller.

No new physical parity lead is claimed. Scoped contracts compare the native
instrumentation AST with I113 and reconstruct its existing Mars-straight
reference samples. This software check does not reproduce a new physical
50-field trajectory. The long episode records all original 50 fields at 5 ms
plus actual held inputs, without the optional full 1 ms force dump. Physics is
still 1 ms. A terminal new command is unheld. Setup ground presses are separate
from controlled demonstration steps.

After static root approval, consumer closure, protocol freeze and contract
checks, this checks exact bindings without a new simulator:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/mars_long_demonstration_20261129/runner/run_case.py \
  --protocol results/mars_long_demonstration_20261129/protocol/frozen_stage01/protocol.json \
  --job mars_long_N --preflight-only
```

Only after explicit root GO, launch the one durable episode:

```bash
.venv/bin/python results/mars_long_demonstration_20261129/runner/launch_batch.py \
  --protocol results/mars_long_demonstration_20261129/protocol/frozen_stage01/protocol.json \
  --campaign results/mars_long_demonstration_20261129/campaign --run
```

The same launch invocation attaches to an existing live coordinator or skips
valid closed output. It refuses to overwrite an attempt, infer an unobserved
exit or silently retry a nonzero/integrity failure. A physical fall with valid
recording remains a scientific result. Completion and application acceptance
are separate.

The launcher prints the coordinator directory under `runner/coordinator_launches/`.
Actual coordinator exit remains outside the sealed campaign; child exit is
`campaign/processes/mars_long_N/observed_exit.json`. Do not mark the episode
complete from a rollout file or visual state alone. After child/coordinator
closure and campaign sealing, run the frozen integrity audit with that exact
printed coordinator path and a fresh output directory:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/mars_long_demonstration_20261129/runner/closure_audit.py \
  --protocol results/mars_long_demonstration_20261129/protocol/frozen_stage01/protocol.json \
  --campaign results/mars_long_demonstration_20261129/campaign \
  --coordinator EXACT_PRINTED_COORDINATOR_DIRECTORY \
  --output results/mars_long_demonstration_20261129/runner/closure_audit_stage01
```

This audit checks source/input and actual-input ledgers, not tracking metrics
or contact-force causality. Only one physical child may run at a time. Do not
delete a failed folder or change route/controller settings to make an existing
attempt pass; preserve that stage and register any necessary later correction.
