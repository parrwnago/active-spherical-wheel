# I-89: holding-feedforward contribution at the late velocity departure

This is a causal diagnostic of one 100 ms interval, not a controller candidate or a full-route recovery result. The frozen analysis completed successfully on the root-sealed N/H physical outputs. Holding the earlier support-feedforward output slightly **worsened the velocity departure at the pre-release endpoint**, while the much larger departure remained in both arms. This experiment does not identify the entire event's cause.

## What was isolated

N is the fresh native I82 B060 baseline. H caches the native `support_torque` output at 105.535 s and substitutes only that vector for command starts in [105.535, 105.635). Observer, estimated normal, reference attitude, LQR gain/error, rolling reference and all other controller calculations remain live. The held vector is the actual support contribution **before** the common synchronization, fade and final clipping stages; it is not an independently held physical motor component after those stages.

The primary comparison is the state at 105.635 s, after the final held interval [105.630, 105.635) and **before** the new release command acts. The command calculated on the 105.635 s row is already the released command; it must not be interpreted as the cause of that same row's state.

The first changed command is at 105.540 s. N/H have identical state, observer and earlier raw 1 ms physics through this time. All 79 precision fields are identical through the 105.535 s anchor. The initial 105.520–105.530 s kick is therefore unchanged. Both arms use the same Gazebo/DART setup, original LQR design and 0.60 m/s operating belt-speed bounds.

## Primary endpoint, before release

| Quantity | Native N | Held-output H | H minus N |
|---|---:|---:|---:|
| Spatial velocity error at entry, mm/s | 6.6591 | 6.6591 | 0 |
| Spatial velocity error at 105.635 s, mm/s | 41.6505 | 45.6811 | +4.0306 |
| Intended-path distance, mm | 5.98937 | 5.97983 | −0.00954 |
| Error from each arm's live desired-up direction, deg | 0.61527 | 0.60245 | −0.01282 |
| Absolute platform tilt, deg | 8.84932 | 8.81895 | −0.03037 |

The native velocity error grows by 34.9914 mm/s over this interval. The 4.0306 mm/s H−N effect is resolved by the prospectively fixed descriptive floor, but it does not remove the main growth and points in the worsening direction at the primary endpoint. The path difference is below the fixed 0.2 mm descriptive floor. These floors are reporting aids, not calibrated statistical noise estimates or adoption gates.

Signed world-axis velocity changes over the active 100 ms are:

| Velocity change, mm/s | N [X,Y,Z] | H [X,Y,Z] | H minus N [X,Y,Z] |
|---|---|---|---|
| Wheel-centre/root | [−39.6873, +0.6990, +3.5769] | [−43.8862, +1.9964, +3.8229] | [−4.1989, +1.2974, +0.2459] |
| Whole-robot COM | [−12.6994, +0.6808, +6.9628] | [−14.2237, +1.4598, +7.4717] | [−1.5243, +0.7789, +0.5089] |
| Root motion relative to COM | [−26.9879, +0.0182, −3.3859] | [−29.6625, +0.5366, −3.6488] | [−2.6746, +0.5184, −0.2630] |

The root change is the signed sum of whole-COM motion and root motion relative to the COM. This accounting avoids interpreting root acceleration as whole-robot momentum change.

## Input and feedback accounting

At the first changed command, support H−N is [+0.000314359, +0.001093930, 0, 0, 0] N m, ordered shaft, shell A, shell B, belt A, belt B. All seven other recorded command-block differences are zero. Transition, heading, fade and clipping deltas are identically zero in both arms throughout the active 100 ms. Consequently, at the first changed command the actual applied-input difference equals the support difference exactly.

The cached support output remains [0.347405022, 0.094290073, 0, 0, 0] N m. N updates its support output as its current state evolves. By the last held command at 105.630 s, the live feedback has responded substantially:

| H minus N at 105.630 s, N m | Shaft | Shell A | Shell B |
|---|---:|---:|---:|
| Support contribution | +0.023100792 | +0.037615865 | 0 |
| LQR contribution | −0.020906908 | −0.032644328 | −0.007204490 |
| Total applied command | +0.002193884 | +0.004971536 | −0.007204490 |

This is closed-loop compensation. The later LQR difference and support difference are not separate independent physical causes. At release the held support difference disappears while the state and LQR still differ; the resulting new command belongs to the separately reported release response.

Every actual request/application ledger closes exactly. The reconstructed −K error ledger has maximum absolute residual 2.22e−16 N m. Neither arm clips a command during the active, release or tail windows.

## Release and tail are separate outcomes

| Quantity | N | H |
|---|---:|---:|
| Maximum spatial velocity error during [105.635,106.0], mm/s | 107.1390 at 105.745 s | 106.5525 at 105.740 s |
| Maximum live desired-up error during release, deg | 1.25829 | 1.26134 |
| Spatial velocity error at 106.0 s, mm/s | 20.3943 | 19.7578 |
| Spatial velocity error at 106.3 s, mm/s | 8.4056 | 8.3017 |
| Intended-path distance at 106.3 s, mm | 8.39079 | 8.31659 |
| Live desired-up error at 106.3 s, deg | 0.42797 | 0.42430 |

The later trajectories are close. A slightly smaller later peak does not reverse the observed worsening at the pre-release primary endpoint, and cannot be attributed solely to the still-held output because the hold has already ended.

All measured active-window ground force is from shell A in both arms. Summed sampled contact force plus gravity closes the whole-COM momentum change: over all 1,300 physics substeps the force-balance residual has RMS norm 0.0002937 N for N and 0.0002959 N for H, with maxima 0.0023912 N and 0.0022829 N. These are sampled force×dt balances, not an exact exported solver impulse. Contact force changes, whole-COM motion and root-relative motion are retained separately in the raw report.

## Learning and limits

The native holding-feedforward update is not demonstrated to be the source of this early velocity growth: preventing its updates for these 100 ms worsens the primary velocity response modestly, and leaves the main event present. This finding is narrower than clearing the entire holding-feedforward design. It does not test other freeze times/durations, remove holding support, establish the cause of the later contact impulse, or establish full 133 s route recovery. It does not alter the production controller or defaults. Earlier attitude-reference freezes and their balance tradeoffs remain distinct experiments.

Six unique prospective pure analysis contracts passed before new data were opened. No new controller acceptance criterion was introduced. The source and definitions are unchanged from [registered_stage01/registration.json](registered_stage01/registration.json), SHA256 `fa5595b2d414f8ca0c6af98a2b1bbcabfa2ed7f5d534f335c325d1107cdf9466`. Root sealed all physical outputs before analysis; the input receipt is [completed_stage01/registered_before_arrays.json](completed_stage01/registered_before_arrays.json).

Evidence: [raw report](completed_stage01/report.json), [response plot](completed_stage01/holding_response.png), [force/command plot](completed_stage01/force_and_command_ledger.png), [two-page PDF](completed_stage01/holding_diagnostic.pdf), [artifact bindings](completed_stage01/artifact_manifest.json). Independent verification and video are handled separately and must be checked before treating this as the final evidence package.

Reproduce the frozen reduction without running physics:

```bash
.venv/bin/python results/holding_feedforward_probe_20261128/analysis/analyze.py \
  --runs results/holding_feedforward_probe_20261128/campaign/runs \
  --seal results/holding_feedforward_probe_20261128/campaign/outputs_sealed.json \
  --output results/holding_feedforward_probe_20261128/analysis/another_fresh_output
```
