# I-118: measured recovery diagram

Use the [stage02 PDF](stage02/empirical_recovery_region.pdf) for the poster, the [editable SVG](stage02/empirical_recovery_region.svg) for layout changes, or the [PNG](stage02/empirical_recovery_region.png) for a quick preview. This compact figure redraws the unchanged I-117 tilt experiment. No new simulation episodes were run.

Each dot is one requested starting roll/pitch offset. Green means the body returned close enough to upright and the stationary target, with sufficiently small body speeds, within the fixed 10-second test. Orange means it remained upright but did not meet every settling condition by 10 seconds. Black crosses mark three simulator startup failures: recovery at those starts is unknown.

| Starting support | Recovered / valid starts | Upright, not settled | Setup gaps |
| --- | ---: | ---: | ---: |
| Shell A, phase +0.30 rad | 58 / 80 | 22 | 1 |
| Shell B, phase −1.00 rad | 80 / 80 | 0 | 1 |
| Belt A, phase π/2 rad | 80 / 80 | 0 | 1 |
| Belt B, phase −1.60 rad | 81 / 81 | 0 | 0 |
| Total | 299 / 321 | 22 | 3 |

The requested velocities were all zero. Each support used the declared 9 × 9 roll/pitch grid, −8° to +8° in 2° steps. Native N ran on a flat plane in Gazebo/DART at **g = 9.81 m/s²**, with a stationary position target and operating belt limits of 0.6 m/s. The nominal support phase is shown in each panel. Recorded initial states include the unchanged 1 μs native reset step.

Recovery requires all four quantities to remain below their limits throughout the final two seconds: body tilt <0.5°, horizontal position error <20 mm, horizontal speed <20 mm/s, and body angular speed <0.05 rad/s. This describes body balance and position recovery; free heading, material angles and internal joint speeds are not settling gates.

The diagram is an **empirical recovery map**, not a certified nonlinear region of attraction. Orange dots are not proof of eventual failure or of lying outside an asymptotic ROA. Samples do not certify the spaces between them. For Shell B, Belt A and Belt B, no unsuccessful recovery boundary was observed among valid starts in this grid; ±8° is a sampling limit, not a maximum recoverable angle. These are four representative support phases under the assumed simulation model, with ideal measured state, not hardware tests or Mars-gravity tests.

The roll/pitch coordinates here differ from a roll/roll-rate section of an LQR Lyapunov ellipsoid. Those diagrams can explain complementary results but should not be overlaid as if they showed the same plane.

Evidence and reproduction:

- [Exact plotted points](stage02/plotted_points.csv), [report and conditions](stage02/report.json), [artifact hashes](stage02/artifact_manifest.json), and [frozen rendering source](stage02/executed_build_empirical_diagram.py).
- [Verification result](review_stage02.json) checks every point against the unchanged [I-117 final report](../../recovery-region/analysis/final_stage06/report.json), all frozen artifact bindings, editable SVG labels, and equality of stage01/stage02 point tables.
- Stage01 is retained as an unsuccessful layout iteration: its legend overlapped the bottom axis labels. Stage02 raises the axes and increases row spacing. It changes no plotted point, classification or physical condition.

From the repository root, use a fresh output directory:

```sh
.venv/bin/python docs/iterations/2026-12-01/lyapunov-roa/empirical_diagram/build_empirical_diagram.py --output /tmp/i118-empirical-reproduction
.venv/bin/python docs/iterations/2026-12-01/lyapunov-roa/empirical_diagram/verify_empirical_diagram.py
```
