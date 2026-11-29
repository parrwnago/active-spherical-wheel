# I112 producer scope

The unchanged EstimatedPlanePredictor is tested using existing I109 native
flat/bank recordings. There is no new Gazebo episode, observer/controller,
optimizer, gain design or known-terrain prediction arm.

Each map has 2,801 short starts at every 5 ms from 5 through 19 s, inclusive.
The 281 every-tenth starts also produce a 0.5 s trajectory with all 100 original
5 ms held inputs. Each long trajectory shares its first predicted node with
the corresponding short result. There are 5,602 start calibrations, not 6,164
independent trials. If all forecasts succeed, 306,200 private 1 ms MuJoCo
integration steps are performed, plus zero new Gazebo integration steps.

Forecast input is the selected start's measured simulated q/v and current
inferred plane/normal/load/friction. The plane is fitted once using the previous
actual input, with the original 3 mm offset bound and 20 iterations. The future
actual input sequence is retrospectively supplied as a known exogenous test
input. It is not information available to an online controller. No future
measured state, contact, inference, reference target or actual terrain is passed
inside a forecast. Future measured endpoint states belong to separate consumers.
The compiled visual hfield has zero collision masks; only the fitted mocap
plane supports the private robot.

The original `transition` resets integration/warmstart fields at its OWN
predicted q/v at every 5 ms input boundary. That exact original method is retained;
this is neither measured-state resetting nor continuous warmstart integration.
There is no alternative integration arm or calibration retry to pass.

Per-case short/long NPZs retain every start and every predicted 5 ms node,
including the initial state. A 0.5 s forecast has 101 states and 100 input holds.
Partial failures retain the initial/valid prefix, failure text and NaN tail.
Calibration misses remain diagnostics and never remove an anchor. Contact
geometry names, family counts and normal-force pressure are captured without
an additional forward call: node zero is the calibration forward contact state;
subsequent nodes are the last native 1 ms solve's contacts after a transition,
not newly evaluated endpoint contacts. They differ in timing and contact model
from the recorded Gazebo preceding-interval contacts.

Family columns are shell_A, shell_B, belt_A, belt_B, rim_A, rim_B, fork, other.
Smooth shell proxies map to shell, finite shell fallback meshes to rim, all
belt geoms to belt, and platform/fork to fork. Unexpected non-floor contact
pairs are labeled other and retained explicitly.

`registered_stage02/registration.json` freezes exact source/input hashes before
real input NPZ payload reads and private integrations. The root protocol links
this producer registration and the separately registered consumers. The
producer does not score model adequacy or compute measured future endpoints.
Canonical source/input preflight:

```sh
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_model_validation_20261129/prediction/run_predictions.py \
  --registration results/bank_model_validation_20261129/prediction/registered_stage02/registration.json \
  --preflight-only
```

After explicit root GO, replace the final flag with `--run --output NEW`.
The closed producer writes `outputs_sealed.json`, whose `files` keys are relative
to its output directory and values contain byte counts and SHA256 digests.
Nine final selected producer contracts passed (the original eight plus one
exact historical-seal namespace/hash guard), with dynamics entrypoints forbidden
for model compilation; the first stage's mistaken count of nine instead of eight is preserved and
corrected explicitly in `contracts_stage01/count_correction.json`.
