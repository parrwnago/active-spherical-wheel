# I-107 — Belt speed handoff: saved-record audit

**Outcome:** The native total belt-B speed command is abrupt, and loaded belt-B contacts exert force toward the departure side during part of the straight-path event. The records do **not** isolate all belt effects from terrain, shell action or the earlier joint-reference event. No new controller or simulation was run.

![Native belt-B command, support and lateral motion](native_belt_handoff.png)

[Reading PDF](../../../../results/straight_belt_transition_20261129/reading_stage01/I107-belt-speed-transition-audit.pdf) · [Compact JSON](compact_report.json) · [Registered source archive](registered_sources.zip) · [Detailed local evidence](../../../../results/straight_belt_transition_20261129/) · [Compact shareable bundle](../../../../results/I107-belt-speed-transition-audit-review-20261129.zip)

## Conditions and timing

Saved **Gazebo Harmonic / gz-sim8 + DART** runs, original straight path, initial shaft **−1.0 rad**, yaw **113°**, 45 s recording, native LQR/momentum observer/inferred-contact feedforward and 120 ms geometric preparation. Control updates every 5 ms; the recorded contact solves are 1 ms. Actual operating caps remain `[1.5, 0.6, 0.6] Nm` and `[0.6, 0.6] m/s` for the belts. MuJoCo is used only for saved-state kinematics in this audit; no dynamics is replayed.

The baseline N and R records come from I-95; Z is the earlier I-100 belt-B feedback ablation; M is I-102's fallback experiment. Duplicate N/R recordings match all 79 saved fields. These are bound older results, not newly completed cases.

At a control row `t`, the recorded state precedes its new command. The new command acts over `[t, t+0.005)`. A force sampled at `t` came from the **preceding held input**; force sampled at `t+0.001` can come from the new input.

## Native chronology

Support entries below are the dominant family and its normal load. Speed components are in m/s; `sync` is the added preparation delta, not a separate motor.

| State time | Actual / inferred support | Previous → new belt B | New command source |
|---|---|---:|---|
| 20.600 s | shell B 17.45 N / shell B 17.85 N | 0 → 0.002091 | Preparation; blend weight 1 |
| 20.605 s | shell B 17.78 N / **belt B 17.82 N** | 0.002091 → **0.255615** | 0.234830 LQR + 0.020784 rolling FF; sync 0 |
| 20.615 s | **belt B 11.29 N** / shell B 16.98 N | 0.258133 → **0** | Feedback/FF become zero; sync 0 |
| 20.800 s | shell B 18.06 N / shell B 18.09 N | 0.028374 → 0.030167 | Unloaded preparation; blend weight 1 |
| 20.925 s | belt B 18.120 N / belt B 18.357 N | **0 → 0.560488** | 0.546193 LQR + 0.014295 rolling FF; sync 0 |
| 21.000 s | shell B 21.487 N / shell B 16.199 N | **0.578787 → 0** | Feedback/FF become zero; belt is unloaded |

The first recorded **1 ms** admitted belt-B force, and its first 1 ms normal load above 5% of robot weight, both occur at **20.606 s**, under the new command issued at 20.605 s. The first **5 ms control-state pressure sample** above that threshold is **20.615 s**. These are different sampling clocks; 20.615 s is not the first raw belt loading. The inferred 5 ms family has already changed at 20.605 s.

The inferred dominant family switches **32 times between 20.430 and 21.000 s**. Some inferred changes precede physical loading and some miss an already loaded belt, so these records do not demonstrate a single constant estimation delay.

At 20.605 s, the belt-feedback row changes from inactive to a substantial body correction. Its LQR terms are approximately 0.156731 from attitude, 0.063058 from angular rate, 0.013173 from position, 0.001782 from linear rate, and 0.000085 from joint rate. The large request is largely balance/state feedback, not rolling feedforward. The small incoming preparation speed is therefore different from the subsequent **total** loaded-drive request.

## Abrupt commands and force direction

The 20.925 s speed step is **+0.560488 m/s in 5 ms**, a command finite difference of **112.10 m/s²**. At 21.000 s it is **−0.578787 m/s in 5 ms**, or **−115.76 m/s²**. These are ideal surface-speed command steps, not measured belt motor accelerations. Both events have zero synchronization blend and delta.

At 20.925 s, the preceding zero-belt-speed hold ends with belt-B lateral force −0.240 N. Under the following 0.560488 m/s hold, three recorded 1 ms solves have approximately **−13.37, −13.39 and −13.41 N** belt-B lateral force. Negative cross direction is the departure side in this event. In contrast, the 21.000 s command drop occurs with belt force zero; not every large command step acts on a loaded belt.

For positive scalar belt speed `u`, the prescribed surface motion is `u * carrier_Y`. At a contact normal `n`, its tangential part is `u * (I − nnᵀ) * carrier_Y`; compatible no-slip root motion has the opposite sign. At 20.605 s the new unprojected belt-B material vector is approximately `[-0.1934, -0.1643, -0.0303] m/s`, with compatible root cross component −0.2423 m/s. This is a kinematic direction, **not** the actual body velocity or an independently measured force contribution. The JSON preserves both belts, the projected contact vectors, and recorded normal/tangential force components.

The 20.800 s frame itself has zero last-solve belt force, shell-B support and body cross velocity −17.339 mm/s. Its new belt command is preparation while unloaded; later solves in the next hold can contact the belt again. A single frame cannot establish which earlier force produced the motion.

## Why the existing “3” acceleration setting does not prevent this

The saved baseline uses `rolling_allocation='least_squares'`. The configured `rolling_acceleration_limits=[100,100,100,3,3]` feeds only the opt-in bounded/feasible **reference allocators**, which native least squares does not instantiate. Even those reference limits would not constrain every later LQR/preparation contribution. The final native command sums those terms, applies unloading fade and an amplitude clip, and has **no total belt-command slew limit**. The Gazebo bridge uses an ideal velocity target per hold, without a belt motor acceleration model.

Source checks: [allocator construction](../../../../src/spherical_wheel/offroad_control.py#L381), [final command and clip](../../../../src/spherical_wheel/offroad_control.py#L710), [belt contact surface prescription](../../../../gazebo/plugin/SphericalWheelBridge.cc#L439), [Harmonic documentation](../../../../GAZEBO.md). The bridge imports `gz.sim8` and CMake finds `gz-sim8` and DART; older closed metadata is not rewritten by this audit.

## What the older causal probe establishes

I-100 removed only the **belt-B LQR output branch** during a selected interval. Event departure peak changed from **151.014 to 143.847 mm**. Belt rolling feedforward, preparation and other commands remained. This is partial causal evidence for that branch; it is not a total-belt ablation or a unique all-belt-versus-slope partition. R/M also change earlier joint-reference/physical histories and are not isolated belt experiments.

The earlier joint-reference spikes are retained evidence, but temporal order alone does **not** prove belt motion cannot cause a later main lateral burst. Likewise, sampled contact-force integrals include terrain-normal and passive-friction effects; they are not actuator causal percentages or exact solver impulse records.

## Proposed next comparison — not implemented

One matched diagnostic could limit the **total belt-B command after feedback and preview**, initialized from the preceding actual held input, while retaining other control and amplitude caps. A prospectively fixed numerical assumption of 3 m/s² would allow at most 0.015 m/s change per 5 ms. The trigger, continuous release and balance/trajectory safety checks would need registration before any run. This is different from smoothing only feedforward or removing only belt feedback. It could also delay needed balance action. **No such controller or physical trial is included in I-107.**

## Preservation and reproduction

Three focused projection/timing/force arithmetic contracts pass; repeated runs of those same tests are not added to the count and are not the full repo suite. The first read-only reducer correctly failed total-command closure on Z because it initially omitted I-100's separately logged feedback-mask delta. Stage01 source and partial outputs are retained; stage02 binds the Z sidecar and includes that explicit delta while preserving the raw native `−K e`. No old scientific result or controller was changed.

The detailed projection supplement uses the recorded **pre-solve** carrier axis, matching the bridge's `PreUpdate`. Stage02's original projection was evaluated at the completed pose. Its force-window sums use completed-solve timestamps; the detailed/I-98 sums use held-start windows. The supplement labels both differences explicitly. Compact evidence uses the corrected pre-solve projection and clear hold timing.

Local commands (do not rerun into an existing output stage):

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q results/straight_belt_transition_20261129/test_arithmetic.py
.venv/bin/python results/straight_belt_transition_20261129/audit.py --register
.venv/bin/python results/straight_belt_transition_20261129/audit.py
.venv/bin/python results/straight_belt_transition_20261129/detail.py
.venv/bin/python results/straight_belt_transition_20261129/finish.py
.venv/bin/python results/straight_belt_transition_20261129/plot_native.py
```

Registrations bind source and saved inputs before new reductions. Raw rollouts remain in the identified older local campaigns; the compact share bundle contains reading material, source snapshots and hashes, not a replacement raw campaign.
