# I-92: late-eight deviation in the user's first screenshot

This is an offline audit of sealed I-91 native-baseline recordings. No controller, gains, limits, reference or simulator state was changed. The three shaft starts are −1.0, +0.3 and +0.9 rad; +9.0 rad in the user message corresponds to +0.9 in the video. Analysis covers physical time 100–106 s, with the screenshot at 103.900 s.

The saved sequence does not support blaming the belt alone. In the +0.3 run, the robot starts moving sideways while the physical support is still the hemisphere. Both unfavorable starts first lose their alignment with the controller's desired body-up direction while on the hemisphere, then encounter rapidly alternating shell/belt support and large, frequently clipped balance commands. This describes the sequence, not a proved force-level cause.

## State at the screenshot

A displayed command is the command calculated from that state; it acts afterward. The input associated with the motion into the state is the preceding held command.

| Shaft start | Physical support in the saved last solver sample | Inferred support at 103.900 s | Timed XY error | Cross-path velocity | Preceding held belt command | New displayed belt command |
|---|---|---|---:|---:|---:|---:|
| −1.0 rad | Shell A: 18.00 N | Shell A | 23.75 mm | +0.010 m/s | 0 | 0 |
| +0.3 rad | Shell B: 9.84 N; belt pressure 0 | Belt B | 214.75 mm | −0.538 m/s | Belt B +0.373 m/s | Belt B +0.600 m/s, clipped from +1.075 |
| +0.9 rad | Shell A: 18.20 N; belt pressure 0 | Belt A | 293.60 mm | −0.105 m/s | Belt A +0.342 m/s | Belt A +0.328 m/s |

Thus, neither right-hand panel proves that the belt is pushing against the ground at that precise instant. The saved instantaneous pressure sample puts the load on the shell. Immediately before and after, real belt contact does occur. A single screenshot hides this alternation.

## Before the large deviation

The following descriptive thresholds locate events; they are not controller settings, causal tests or acceptance gates. Cross-path velocity is measured perpendicular to the current planned XY velocity. Body-up error is relative to the native controller reference, not to world vertical.

| Event | +0.3 rad | +0.9 rad |
|---|---:|---:|
| Return from preceding belt episode to shell | 102.575 s | 102.115 s |
| Body-up error first exceeds 2 degrees after that return | 102.890 s | 102.565 s |
| Absolute cross-path speed first exceeds 0.05 m/s | 103.105 s | 102.760 s |
| Renewed physical belt pressure first exceeds 0.1 N | 103.220 s | 102.760 s |
| Renewed inferred belt support first exceeds 0.1 N | 103.210 s | 102.760 s |

At the 2-degree crossings, the controller's desired body-up vector has changed only 0.0030 degrees (+0.3) and 0.0023 degrees (+0.9) since the return to shell. The body is moving away from an almost unchanged desired lean; these crossings are not a sudden requested lean change. In +0.3, the 0.05 m/s lateral threshold is crossed 115 ms before renewed physical belt pressure is recorded. In +0.9, lateral-speed and belt-pressure crossings share the same saved 5 ms row; their ordering cannot be resolved.

## What the large belt requests contain

The large requests during the subsequent shell/belt alternation are predominantly LQR feedback, with a small rolling feedforward term:

| State reached | Belt | Preceding LQR term | Preceding rolling feedforward | Request | Applied |
|---|---|---:|---:|---:|---:|
| +0.3, 103.500 s | B | +1.3211 m/s | −0.0027 m/s | +1.3185 m/s | +0.6000 m/s |
| +0.3, 103.800 s | B | +1.8118 m/s | −0.0135 m/s | +1.7983 m/s | +0.6000 m/s |
| +0.9, 103.000 s | A | +0.8390 m/s | +0.0021 m/s | +0.8411 m/s | +0.6000 m/s |
| +0.9, 103.400 s | A | +1.8668 m/s | −0.0093 m/s | +1.8575 m/s | +0.6000 m/s |

The smaller belt command while shell support is inferred can come from the existing transition preparation. At +0.3, 103.900 s, the preceding +0.373 m/s is entirely that transition term, whereas the newly calculated +1.075 m/s comes from the newly selected belt feedback mode. At +0.9, 103.900 s, the preceding +0.342 m/s is +0.361 m/s LQR plus −0.019 m/s rolling feedforward. These are different command stages and should not be conflated.

The −1.0 start remains on shell A throughout this event except for one unloaded last-solve sample at 105.525 s. Its belt commands stay zero and its timed error stays below 37.55 mm over 100–106 s. This is a useful comparison, but the three configurations are different trajectories through joint/contact state; it is not a controlled removal of belt actuation.

## What is established and what remains uncertain

The recordings establish a coupled loss of body-up tracking, lateral departure, shell/belt switching, occasional inferred/physical family disagreement and feedback saturation. The reference lean is initially nearly constant. They do not establish that a wrong belt command alone caused the departure, that terrain change alone caused it, or that an observer computation delay caused the family disagreement. In particular, the observer can switch to belt before the physical last-solve sample does (+0.3 at 103.210 versus 103.220 s); disagreement is not consistently a simple late estimate.

Pressure by contact family, pressure-weighted points, aggregate ground force/moment and aggregate slip are available. Per-contact force vectors, per-contact normals and the complete 1 ms force history were not preserved for these two cases. The pressure record is the last solver sample at each 5 ms controller boundary, not a complete interval force ledger. Therefore even a loaded moving belt would demonstrate plausible actuation involvement, not its isolated contribution to the sideways acceleration. The report's belt-direction comparison is kinematic and uses the inferred tangent plane; it is not a measured traction vector.

Evidence: [registered source/data hashes](completed_stage01/registered_before_arrays.json), [complete event report](completed_stage01/report.json), [event plot](completed_stage01/late_eight_event.png), [onset table](completed_stage02/anchors.csv), [onset registration](completed_stage02/registered_before_arrays.json). Reproduce into a fresh output directory by copying the audit source and changing its stage destination; completed directories deliberately reject overwrite. The saved source is [analyze.py](analyze.py) and [close_report.py](close_report.py).
