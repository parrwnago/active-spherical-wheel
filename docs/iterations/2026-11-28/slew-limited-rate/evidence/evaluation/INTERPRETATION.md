# I-88: a gentler rate reference, earlier benchmark return, two remaining regressions

Completed one fresh native N / slew-limited S pair. **STOP_CANDIDATE, 77 of
79 fixed checks pass.** All integrity, reference-isolation, final-world-rate
slew and primary recovery checks pass. The two failed checks are focus velocity
residual and the new prospective terminal-spin nonregression gate.

[Canonical report](completed_stage01/report.json) ·
[Local comparison](completed_stage01/local_response.png) ·
[Full benchmark comparison](completed_stage01/comparison.png) ·
[Two-page PDF](completed_stage01/comparison.pdf).

## Comparison boundaries

Two fresh Gazebo/DART runs retain the original native desired-angle rule,
momentum observer, contact inference, holding feedforward, gain/drive routing,
rolling/preparation algorithms and 0.60 m/s operating belt bounds after the
original 0.30-based design. N exactly reproduces all 79 B060 fields. S changes
only the feedback angular-rate reference, with a fixed 150 degrees/s² sampled
WORLD slew bound and an end-stop constraint returning that reference to zero.
This is rate shaping, not a changed target angle or a physical acceleration
guarantee. The active window remains 105.4–106.3 s.

Historical I-87 R is displayed as a dashed reference and copied numerical
context from its already closed report/signals. It is not a third fresh run
and its original decision is not regraded against I-88's new terminal gate.

| Measure | Fresh N | Historical I-87 R | Fresh S |
| --- | ---: | ---: | ---: |
| First 2 s benchmark recovery entry | 117.675 s | 116.415 s | 115.685 s |
| Stays good from that entry through 133 s | Yes | Yes | Yes |
| Focus spatial velocity peak | 107.139 mm/s | 278.145 mm/s | 150.457 mm/s |
| Focus spatial velocity RMS | 48.161 mm/s | 75.253 mm/s | 56.792 mm/s |
| Focus 50 ms wheel-centre acceleration peak | 0.806 m/s² | 5.987 m/s² | 1.980 m/s² |
| Full 50 ms acceleration peak | 4.640 m/s² | 5.987 m/s² | 4.640 m/s² |
| Full XY speed peak | 257.272 mm/s | 294.018 mm/s | 257.272 mm/s |
| Moving timed XY RMS | 23.362 mm | 23.063 mm | 23.000 mm |
| Full timed XY peak | 72.167 mm | 69.021 mm | 68.221 mm |
| Actual-bound clipping | 0 s | 0 s | 0 s |

Focus is the fixed 105.4–106.1 s interval. Acceleration is the norm of the
recorded wheel-centre 3D velocity change over 50 ms. S blunts the rejected R
spike substantially and removes its full-run acceleration/XY-speed and
final-quarter acceleration regressions. Its local velocity peak still exceeds
N's fixed allowance: **150.457 versus 127.853 mm/s allowed**.

## Earlier benchmark recovery is not an isolated impulse-response latency

S improves the primary benchmark entry by **1.990 s versus N**, and by
0.730 s versus historical R. Both fresh arms stay in the primary bands
afterward through 133 s. The primary score covers the existing post-anchor
history, including later terrain encounters; do not label that difference as
the response delay to one identical imposed contact impulse.

The fixed secondary local ledger gives a more qualified account:

| Local path-motion entry | N | Historical R | S |
| --- | ---: | ---: | ---: |
| First threshold return after qualifying departure | 106.005 s | 105.675 s | 105.765 s |
| First continuous one-second entry | 106.005 s | 105.865 s | 105.995 s |

S's first threshold return is followed by another bad-state interval at
105.810–105.960 s. Its first one-second entry is only **0.010 s earlier than
N**, despite the earlier threshold crossing. This prevents overstating the
local benefit. The policy starts before the old unloading event, so later
physical contact histories can differ between arms too.

## Terminal rotation remains worse than the native allowance

The canonical 131–133 s window contains 401 states in both arms. Both satisfy
all samples of the position, XY-speed and native-up bands, and both fail the
strict 0.05 rad/s spin band. Maximum absolute world-Z spin changes from
0.106371 rad/s (6.095 degrees/s) for N to **0.114645 rad/s (6.569 degrees/s)**
for S. The prospective I-88 allowance is native plus max(0.005 rad/s, 5% of
native), or **0.111689 rad/s** here. S fails it.

Tail maximum XY speed is 0.290→0.749 mm/s, maximum goal distance 0.970→1.499 mm,
and native-up peak error 0.0042→0.0148 degrees. Those remain inside their
existing settling bands, but earlier path-motion return is not complete
rotational settling. The new spin gate was fixed before new I-88 arrays were
read and does not change I-87's original evaluation.

## What the rate bound establishes

S's final supplied world-rate norm peaks at **24.124 degrees/s**. Its maximum
sampled world-rate slew reaches 150 degrees/s² within the registered numerical
tolerance, including release to zero. No extra angle shaping, observer input
or actuator clipping is introduced. A world reference slew bound does not
bound body-coordinate derivatives, gain changes, motor-command slew or actual
wheel-centre acceleration; the observed motion checks remain necessary.

The final rate state retains a maximum 0.001247 rad/s component about the
current desired up, as permitted by the projection design. The raw geodesic
target excludes carried-yaw differentiation; the slew-limited stored vector
need not remain exactly perpendicular to a changing up direction. This
component alone does not establish the cause of terminal rotation.

## Decision and limitations

Retain the original native controller. Record S as a useful partial result:
the final reference slew bound is met, the previous severe burst is reduced,
and the late benchmark recovery is earlier. It still fails the native local
velocity allowance and the terminal-spin condition, so it is not adopted.
No parameter search or additional candidate is validated by this comparison.

Nine prospective synthetic scoring/reference/slew/terminal contracts pass;
they are not a full repository suite. Historical R adds no new physical trial.
This remains one start, one route and one clock-gated diagnostic. No general
event detector, multi-contact estimator, robust stability claim or default
change follows. The native desired-up target is state dependent, so its rate
continues to form an additional feedback path rather than an independent
planned motion signal.
