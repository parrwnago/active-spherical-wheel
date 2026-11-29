# I-100 — isolate belt feedback during the straight-path departure

**Status: completed causal probe; modest benefit, not a deployable fix.**

Both45s scientific recordings complete with9001states and observedexit0, no
reported physical failure. N reproduces all79 original I-91 fields. Removing
this belt-feedback branch influences the event but does not eliminate the
large departure or satisfy rotation settling. Keep the selected baseline.

## Completed comparison

| Measure | Native N | Belt-feedback probe Z |
| --- | ---: | ---: |
| 20–24s path departure peak | 151.014 mm | 143.847 mm |
| 20–24s timed-error peak | 154.750 mm | 147.478 mm |
| 20–24s50ms root acceleration peak | 4.212 m/s² | 3.578 m/s² |
| Whole45s50ms root acceleration peak | 4.613 m/s² | 4.762 m/s² |
| Whole45s total angular-speed peak | 1.480 rad/s | 1.493 rad/s |
| Final2s maximum goal distance | 10.619 mm | 12.058 mm |
| Final2s maximum XY speed | 46.562 mm/s | 13.793 mm/s |
| Final2s maximum total angular speed | 0.29609 rad/s | 0.09379 rad/s |

Native fails three original strict checks: moving path peak, final position/
speed/balance and full-platform rotation. Z passes the first two, but still
fails full rotation (limit0.05rad/s). It is not an accepted stop or a robust
configuration-based policy. Whole acceleration is slightly worse, with its
peak at29.890s versus N30.105s, well after the intervention.

The82-row clock window contains48nonzero mask rows,20.605–20.910s, with maximum
removed belt-B feedback0.535957m/s. All48 have a nonzero effective post-sync
change. N/Z histories remain exact through20.585s; first changed input is
20.605s and first physical-state change20.610s. The upstream shaft/shell burst
was not removed. At the21s restoration edge, raw belt-B LQR feedback is already
zero: this case has no direct mask-restoration step. The different actual
belt-speed steps there reflect different histories, not a nonzero mask ending.

Independent evaluation agrees on471 report comparisons (436scalar,32boolean,
3other), maximum discrepancy4.44e-16. Both4000solve/800hold captures pass held
input checks. Final20focused feature/runner/primary contracts and4separate
independent arithmetic contracts are scoped checks, not the full repository
suite or new physical trials. A first test invocation selected nonexistent
filenames and ran0tests; the corrected invocation passes, with the failed setup
record preserved. Feature source/settings were fixed before physics.

[Full45s comparison at2×](../../../../results/belt_transfer_response_20261129/publication/full_stage01/straight_native_vs_Z_full_2x.mp4),
[fixed20–24s event at1×](../../../../results/belt_transfer_response_20261129/publication/event_stage01/straight_native_vs_Z_event_1x.mp4).
All532encoded frames decode and pose/clock/model checks pass; final45s command
is explicitly unheld. Media source was registered before N launch; the initial
pre-registration syntax correction is retained. No outcome-based cuts.

[Plain findings PDF](../../../../results/belt_transfer_response_20261129/analysis/findings_stage01/I100-belt-feedback-findings.pdf),
[combined I100–I102 straight-path PDF](../../../../results/reference_minimum_violation_20261129/analysis/findings_stage01/I100-I102-straight-diagnostic-findings.pdf).

Exact protocol SHA
`1985a0ca10d177a2a2e32bde549322b982a4deae179b9517832705fc88cf3736`
binds111sources/92inputs. Campaign seal1320files SHA
`81ccd8f24b572cee58cc916b91fbebdc40a4bb7045369dcfe77d1c5e7ad230e8`.
No broader deployment or claim of belt/terrain causal percentages follows.

## Original approved design, retained

I-98 finds large opposing shaft/shell reference components followed by outward
belt commands and recorded belt contact forces. This does not establish the
belt-feedback contribution separately from the upstream burst, terrain, slip
or the balance response. Test one explicit counterfactual before designing a
new transition policy.

## Declared Z intervention

In the original straight -1.0rad case, during control indices4118<=i<4200,
corresponding to[20.590,21.000)s, remove only belt B's native LQR contribution
from the pre-synchronization command. Add an explicit delta equal to the
negative of that contribution; keep the raw `-K e` field unchanged. Preserve
equilibrium, rolling feedforward, static support terms, all joint torques and
references, gain routing, observer/normal estimation, preview and fade/clipping.

Incoming-drive preparation stays active and may replace part of the removed
feedback when the controller considers the belt unloaded. Record the actual
pre/post-sync effect and every original command component. Do not hide the new
delta inside an old LQR or support field. No contact truth or map information
enters the command. Strict native-input and declared-delta checks apply.

The time gate isolates a known event; it is **not** a deployable contact or
configuration policy. Its end can restore a command abruptly. Measure that
restoration and the full remaining route. A result here may implicate or reject
this particular feedback branch; it cannot assign force-cause percentages or
prove that every lateral balance command is wrong.

## Frozen comparison scope

Fresh N versus Z, original I-91 Gazebo Classic/DART straight -1.0rad, yaw113°,
full45s including10s goal hold. Original gain design/torque limits,
experimental.60m/s belt operating caps,5ms control/1ms physics, free heading,
exact simulated body state and inferred online contact information. Capture all
1ms diagnostics20–24s, retaining zero-normal/nonzero-tangential rows.

Require fresh N all79 equality with original I-91; upstream reference burst and
history before the first mask effect remain unchanged. Freeze source, settings,
definitions and contracts before launching detached serial cases. Preserve any
failed or interrupted attempts; no source/default modifications are implied.

This first probe is descriptive. Report fixed-window and whole-route path/timed
error, used/raw/saved-native attitude errors, absolute tilt,50ms root acceleration,
total angular speed, clipping, first changes and all original I-91 full-route/
goal-settling checks. A smaller departure with lost balance or worse stopping is
not an acceptable fix. Any configuration-triggered, smoothly blended successor
requires a separate recorded design; it is not launched automatically.

Evidence will be preserved under `results/belt_transfer_response_20261129/`
with compact reports/source and fixed comparison media here.

## Preserved reading and reproduction evidence

- [Compact report/source/media receipts](evidence/), [file hashes](manifest.json),
  [exact source archive](exact_sources.tar.gz), and [curation receipt](curation_receipt.json).
- [Verified portable review ZIP](../../../../results/I100-belt-feedback-transfer-review-20261129.zip)
  includes both fixed videos, the findings PDF, reports and current control context.
  [Review member hashes](review_bundle_receipt.json) identify the exact reading copy.
- The separate full local archive is
  `results/I100-belt-feedback-transfer-full-evidence-20261129.tar.gz`.
  It preserves every stage, including the initial media setup error.

Reproduction uses the preserved result-owned runner and frozen protocol. From the
repository root, inspect `runner/run_case.py --help` and run fresh N then Z into a
new campaign directory; Z takes the new N path via `--native`. The original
physics environment, I-91 baseline and terrain assets remain required. To repeat
only the numerical check without new physics, invoke
`verification/verify.py --native <closed N> --candidate <closed Z> --output <new directory>`.
Use a new output directory; closed registrations and reports are never overwritten.
The raw archive includes all input paths and source-bound reproduction scripts;
this compact copy alone does not contain dense rollouts or an installed simulator.
