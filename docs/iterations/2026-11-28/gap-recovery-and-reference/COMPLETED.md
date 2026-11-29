# I-95 completed: local benefits, both candidates rejected

Four Gazebo Classic/DART runs completed successfully, each with 9,001 recorded
states through 45 s. These are two independent paired experiments, not a
combined controller. Both candidates failed their **prospectively registered
paired continuation gates**. The selected native baseline is retained;
repository defaults are unchanged.

The shared controller is the original scheduled LQR, momentum observer,
inferred-contact support/rolling feedforward and native 120 ms geometric
preparation. Heading is free; there is no camera or terrain-map input. The
physical/mirror operating bounds are `[1.5, 0.6, 0.6]` N m for shaft/shells and
`[0.6, 0.6]` m/s for belts; the original gain-design bounds and gains are retained.
Reference paths, starts and clocks are unchanged from I-91.

## R: current-gain reference headroom

Straight path, shaft start -1.0 rad, original yaw 113°, full 45 s including the
10 s goal hold. R scales only the travel-induced three joint-rate references
using the exact current gain and total pre-sync command headroom. Attitude,
position, measured-rate damping and feedforward remain native. It explicitly
falls back to the native reference if the reference scale alone cannot make the
command feasible. This is not constrained LQR or a stability guarantee.

| Metric | Native N | R | Registered result |
| --- | ---: | ---: | --- |
| Local geometric peak, 20.4–24 s | 151.014 mm | 68.622 mm | Pass: at most 50% of N |
| Whole 45 s geometric RMS | 33.850 mm | 15.102 mm | Pass |
| Whole timed RMS | 36.985 mm | 20.968 mm | Pass |
| Whole absolute tilt peak | 8.389° | 8.389° | Pass |
| Whole 50 ms acceleration peak | 4.613 m/s² | **6.740 m/s²** | **Fail: limit 5.074 m/s²** |
| Clipped-command exposure | 0.145 s | 0.095 s | Pass |
| Final 2 s maximum goal distance | 10.619 mm | 1.511 mm | Paired allowance passes |
| Final 2 s maximum XY speed | 46.562 mm/s | 0.108 mm/s | Paired allowance passes |
| Final 2 s maximum total angular speed | 16.965°/s | 4.701°/s | Original rotation requirement still fails |

R first changes a command at 20.430 s; state/observer changes begin at 20.435 s.
It improves this particular burst and subsequent arrival. Under the original
I-91 strict full-route criteria, N fails moving geometric peak, final position/
speed/balance hold and full-platform rotation hold. R passes the first two but
still fails rotation hold (limit 2.865°/s). Its 45 s endpoint goal distance is
1.333 mm. The final-2-s geometric route distance, 0.709 mm, is **not** goal distance.

The increased acceleration at 32.120 s prevents broader R testing under the
registered continuation rule. A registered **posthoc** audit finds scale exactly
1 throughout 31.8–32.4 s, with the last changed reference at 20.815 s. The
32.120 s metric spans velocity samples from 32.070 to 32.120 s. Shell/belt
handoffs and a gain jump occur in that interval, with inferred/actual belt A
agreeing, but this does not isolate their physical contribution. The peak is not
a contemporaneous scale-recovery spike; R changed the earlier motion history.

## G: bounded posture transfer out of a two-rim stall

Eight path, shaft start +0.9 rad, original yaw 158°, same rough-stress route.
Only the first 45 s of the original 133 s case were run. G detects persistent
travel demand with near-zero motion and inferred two-rim support, then adds a
bounded world-horizontal lean offset to unload one rim. Maximum added offset
is 2.5°, requested rate 0.8°/s, with smooth return and unchanged estimator hold.
Its added target is geometrically capped at 14°; an already steeper native
target receives no added offset.

| Metric | Native N | G | Registered result |
| --- | ---: | ---: | --- |
| Longest sampled stall span, 25–40 s | 10.285 s | 2.815 s | Pass: at most 5 s |
| Local timed-error peak, 25–40 s | 227.313 mm | 83.436 mm | Pass: at most 70% of N |
| Whole geometric-error peak | 95.380 mm | 42.162 mm | Pass |
| Whole absolute tilt peak | 8.377° | **11.391°** | **Fail: limit 10.377°** |
| Error to timed target at 45 s | 6.759 mm | **37.857 mm** | **Fail: limit 16.759 mm** |
| Whole 50 ms acceleration peak | 2.214 m/s² | **5.655 m/s²** | **Fail: limit 2.464 m/s²** |
| Whole total angular-speed peak | 0.581 rad/s | **1.093 rad/s** | **Fail: limit 0.668 rad/s** |
| Clipped-command exposure | 0 s | **0.310 s** | **Fail: limit 0.050 s** |

Stall span is last-minus-first sampled time; sampled low-motion exposure is
10.290 s for N and 2.845 s for G. Neither number establishes an exact continuous
physical duration. G first changes the command at 28.345 s and the state at
28.350 s. At 45 s the path is still moving; this prefix cannot establish goal
arrival or final rotation settling.

The separately registered **posthoc** chronology shows return starts at 31.190 s,
mode becomes idle at 36.520 s, and the added offset at the 38.285 s tilt peak is
only 0.000407°. At that point the branch's own unmodified native target is
11.052°. In 41–42 s the added offset is negligible while the native target rate
peaks at 172.867°/s. Thus the later peaks occur after active transfer. This does
not prove they are independent of the changed earlier path or isolate a force
cause; it also does not excuse any failed gate.

## Verification, setup corrections and limits

- Fresh N runs reproduce all 79 I-91 fields: full straight run, common eight
  prefix with the terminal command-held mask correctly indicating the 45 s stop.
  Both candidate histories match N exactly before their first permitted effect.
- Declared feature guards, actual gain/error/LQR ledgers, unchanged estimator
  inputs, command clipping and captured 1 ms held inputs pass independent checks.
  Raw native, actually used and saved-baseline attitude targets stay separate.
- Independent arithmetic agrees with primary evaluation: R has 296 comparable
  scalars and 17 gate decisions; G has 266 scalars and 11 decisions. Maximum
  discrepancy in either comparison is 8.88e-16. This is verification of the same
  four runs, not additional trials.
- Focused tests: R has 10 final pure contracts; G has 9 behavior/geometry
  contracts; the final runner preflight has 8 selected contracts; the independent
  metric implementation has 4 contracts. These are separate scopes with earlier
  overlapping stages; none is described as the full repository suite.
- Prephysics source stages preserve the evaluator tuple/strict-performance-key
  correction. The first technical process attempt rejected repeated access to
  the **same** physical plant and exited 1 with zero command rows. Its source and
  outputs remain under `campaign/`; the corrected guard rejects replacement
  objects while permitting the same plant. Completed runs are under
  `campaign_stage02/`, protocol `frozen_stage03`, SHA256
  `53261e2006dd806452f080b89df42deb00de00098ec771b5f20e452231ff5f17`.
- R preserves raw allocation output separately from the actually used feedback
  reference. The tolerance-edge development fix and adapter bookkeeping are
  preserved before source freeze. Later source snapshots are not attributed to
  earlier trials. Candidate inherited boundary flags are qualified by explicit
  feature guards; they do not mean unmodified native references.

The late-eight deviation is not explained by R: on saved +0.9 data its first
possible action is 103.615 s, after the 102.760 s departure onset. The next
separate hypothesis concerns gain scheduling across a missing shell-calibration
interval. Native shell A joins +1.25 to +1.90 rad, and shell B joins -1.90 to
-1.20 rad, although those intermediate flat calibration poses used belt support.
On uneven ground the current shell can carry load there. The native vertical
phase and actual shaft motor-lever branch can then disagree.

A proposed I-96 probe restricts the shell lookup to existing calibrated samples
on the actual shaft's `cos(shaft)` sign branch, preserving native phase, belt
lookup, all gain rows/load weights and ordinary shaft row. The diagnostic
`cos(shaft)*(K[shell_A,roll]+K[shell_B,roll])` includes **both** shell motor rows;
it describes direct motor reaction about fork roll, not complete contact-mediated
authority or a stability proof. Registered saved-state shadows change its sign
in the two identified shell-return examples, but cannot predict the resulting
trajectory. Near-zero lever branch changes can be discontinuous. I-96 is a
separate causal experiment, not an adopted repair or an I-95 gate adjustment.

## Evidence and reproduction

Local ignored evidence root:
[`results/gap_recovery_and_reference_20261128/`](../../../../results/gap_recovery_and_reference_20261128/).

- [Registered criteria](../../../../results/gap_recovery_and_reference_20261128/evaluation/definitions.json),
  [independent R report](../../../../results/gap_recovery_and_reference_20261128/verification/completed_reference_stage01/report.json),
  [independent G report](../../../../results/gap_recovery_and_reference_20261128/verification/completed_gap_stage01/report.json).
- [R movie, complete 45 s at 2×](../../../../results/gap_recovery_and_reference_20261128/publication/reference_stage01/reference_native_vs_R_full45s_2x.mp4),
  [G movie, complete 45 s prefix at 2×](../../../../results/gap_recovery_and_reference_20261128/publication/gap_stage01/gap_native_vs_G_full45s_2x.mp4).
- [R/late-eight registered audit](../../../../results/gap_recovery_and_reference_20261128/late_gain_candidate/completed_stage01/report.json),
  [G posthoc audit](../../../../results/gap_recovery_and_reference_20261128/gap/posthoc_motion_stage01/report.json),
  [late-eight figure](../../../../results/gap_recovery_and_reference_20261128/late_gain_candidate/figures_stage01/late_eight_gain_shadow.png),
  [R acceleration figure](../../../../results/gap_recovery_and_reference_20261128/late_gain_candidate/figures_stage01/R_posthoc_acceleration.png).
- [Independent verifier](../../../../results/gap_recovery_and_reference_20261128/verification/verify.py).
  Reproduce reductions with `--feature reference` or `--feature gap`, paired
  `--native`/`--candidate` folders in `campaign_stage02/`, and a **new** output
  directory via `--output`. No physics rerun is needed to reproduce these reports.

Large raw rollouts and movies remain local. Tracked compact snapshots are
curated separately; links into `results/` require this local evidence bundle.
