# I-111 physical campaign runner

This runner owns exactly three fresh serial jobs: `bank_N`, `bank_C`, `bank_P`.
All use the immutable I-109 bank mesh/route, phase −1 rad, yaw 0, original
LQR/momentum observer/current support and gains, 5 ms commands, 1 ms physics,
32.5 s duration, and the 0.6 m/s operating belt caps. The last 10 s hold the goal.
No native source, default, camera, force sensor or motor-cap change is included.

`N` must reproduce all 50 I-109 `bank_N` precision arrays byte for byte. `C`
coordinates the full shaped current-observer tilt rate and the rolling drive
reference. `P` adds a bounded contrast between ideal terrain at nominal route
`t + 0.5 s` and `t`; it does not receive future physical contacts, loads or poses.
The provider owns an independent analytic terrain/path clone. Physical terrain
methods and solved contact queries remain forbidden inside every command.

Raw incoming current-native references are saved separately from the used
references. The raw pre-sync shadow is a same-state algebraic diagnostic, not a
second native rollout or a final command with a second preview. Current gain,
holding torque, normal, observer and vertical-reference rule remain checked.
Used references explicitly persist in the controller's existing dropout cache.

`precision.npz` retains the original 50 field names. `native_feedback_boundary_verified`
and `original_native_output_policy_unchanged` are true only in N. The old blanket
`no_truth_or_terrain_read_during_command` is false in P because its ideal map read
is declared. Separate sidecar flags identify the checked current-holding and
information boundaries. `feature_rows.jsonl` records each policy's raw/used
references, inferred records, generator state, allocation residuals and a held
mask. All five actual 1 ms substeps per held command are saved in `substeps.npz`.
The terminal newly computed command is saved but not held.

C and P require the same initial physical state, observer state and prior actual
input as fresh N. P additionally checks its all-49-field precision prefix against
C before the first nonzero map contrast, excluding only declared map-access
metadata, and checks physical/observer/prior state at that boundary. No
post-contrast C/P equality or candidate-to-native trajectory equality is claimed.

After source registration, actual-environment preflight and explicit root GO,
launch jobs one at a time with:

```sh
.venv/bin/python results/coordinated_terrain_preview_20261129/runner/launch.py \
  --job bank_N --campaign results/coordinated_terrain_preview_20261129/campaign --run
```

Only after its durable observed exit and valid saved receipt may `bank_C` run;
then `bank_P`. The launcher resolves their native/current recordings from the
same campaign. There are no automatic retries or extra arms. Explicit physical
close and first-exception preservation cover setup, episode and postprocessing
errors. Completion, integrity, absolute performance and continuation hypotheses
are separate findings. Incomplete trajectories retain the fixed planned final
window rather than substituting their last two seconds.
