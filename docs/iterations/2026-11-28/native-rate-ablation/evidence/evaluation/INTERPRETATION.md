# I-87 rate-only ablation: earlier durable return, sharper local response

Completed one fresh N/R pair; **STOP_CANDIDATE, 70 of 74 fixed checks pass**.
All hard integrity/reference-boundary checks pass. No default change or
accepted recovery improvement follows from the completed simulations alone.

[Canonical report](completed_stage01/report.json) ·
[Local response](completed_stage01/local_response.png) ·
[Full recovery comparison](completed_stage01/comparison.png) ·
[Two-page PDF](completed_stage01/comparison.pdf) ·
[Separate final-hold addendum](terminal_completed_stage01/report.json).

## Comparison and the result we must retain

Both arms use original native LQR/observer/contact inference/feedforward and
0.60 m/s operating belt limits, with the original 0.30-based gain design. R
retains the native angle rule, holding, routing and nonangular references and
adds only a causal desired-up angular-rate reference inside 105.4–106.3 s.
The rate uses the minimal rotation between consecutive desired-up vectors,
mapped into the actual body frame, capped at 60 degrees/s and multiplied by
fixed 0.1 s quintic entry/release ramps. No simulator contact/terrain enters
this rate estimate.

Fresh N reproduces all 79 original I-82 B060 arrays over 26,601 rows. R's
first applied-command difference is **105.405 s**. The preceding measurement
history and all 79 fields through 105.4 s reproduce exactly. Because the first
change precedes the old 105.525 s unloading, the later arms have different
physical histories. This is a matched-prefix policy comparison, not a replay
with identical imposed contact impulses or a same-state physical intervention.

| Measure | Native N | Rate-only R |
| --- | ---: | ---: |
| Primary two-second recovery entry | 117.675 s | 116.415 s |
| First qualifying two-second run stays good through 133 s | Yes | Yes |
| Focus spatial velocity peak | 107.139 mm/s | 278.145 mm/s |
| Focus spatial velocity RMS | 48.161 mm/s | 75.253 mm/s |
| Full 50 ms acceleration peak | 4.640 m/s² | 5.987 m/s² |
| Full XY speed peak | 257.272 mm/s | 294.018 mm/s |
| Moving timed XY RMS | 23.362 mm | 23.063 mm |
| Full timed XY peak | 72.167 mm | 69.021 mm |
| Final goal error | 0.877 mm | 0.892 mm |
| Own-bound clipping | 0 s | 0 s |

R improves the primary entry by **1.260 s** and passes that benefit/persistence
requirement. It fails four nonregression gates:

- Full acceleration 5.987 versus allowed 5.204 m/s².
- Focus spatial velocity peak 278.145 versus allowed 127.853 mm/s.
- Full XY speed 294.018 versus allowed 292.999 mm/s.
- Last nominal path quarter acceleration 5.987 versus allowed 4.235 m/s².

The local desired-up error peak also rises from 1.258 to 2.065 degrees, though
the fixed nonregression allowance passes. Full tilt and spin maxima are
unchanged because those maxima occur in the common earlier history. The four
nominal quarters are sections of this one figure-eight, not four independent
turning trials or a broader trajectory suite.

The secondary local ledger first returns to its velocity/path/balance bands
at 106.005 s for N versus 105.675 s for R. That first threshold entry is not
the later two-second durable recovery and cannot replace the primary score.
Postrelease 106.3–108 s velocity/path/acceleration checks pass; the sharpest
regression occurs within the intervention window.

## Terminal rotation remains a limitation

The separate 131–133 s addendum was registered before any new I-87 array reads.
It does not change the canonical acceptance gates. Both arms satisfy every
sample of the 20 mm goal, 20 mm/s speed and 2-degree native-up bands, and both
fail the strict 0.05 rad/s rotation band:

| Last-two-second measure | N | R |
| --- | ---: | ---: |
| Maximum absolute world-z rate | 0.106371 rad/s | 0.115026 rad/s |
| RMS world-z rate | 0.106082 rad/s | 0.114946 rad/s |
| Maximum XY speed | 0.290 mm/s | 0.414 mm/s |
| Maximum goal error | 0.970 mm | 1.419 mm |

R's terminal spin is about 8.1% larger. Earlier durable path-motion return is
therefore not proof of complete stopping or improved heading behavior.

## Learning and decision

Supplying this desired-up rate changes the closed-loop response and trades
faster return for a much sharper initial motion. It does not establish that
the native zero-rate convention was a bug or a complete explanation of the
original excursion. The target derives from the current inferred contact and
robot state, so its derivative introduces another feedback path rather than
an independent externally planned angular trajectory. The candidate's rate
approaches its registered cap during the sharp transient.

Retain native N and reject this fixed rate-only candidate. Preserve the primary
benefit and all regressions in the iteration record. Do not tune parameters or
silently adopt R based on the earlier return. This is one configuration, one
route and one fixed local intervention, with no multi-contact estimator,
camera expansion, broad robustness claim or new controller design established.
