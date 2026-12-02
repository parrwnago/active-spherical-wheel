# I-116 — contact estimation and native geometric preview

This is a **completed, posthoc reduction of one existing simulation episode**,
I-114, with I-115's reconstructed preview geometry. It runs no physics,
controller, observer or state update. The question is whether the contact
observer identifies the active drive family and whether native geometric
preview anticipates subsequent physical loading. These were exploratory
analysis choices after the historical episode was known, not acceptance gates.

Use the [final figure PDF](revision04/contact_and_preview.pdf),
[SVG](revision04/contact_and_preview.svg), [PNG](revision04/contact_and_preview.png),
[numerical report](revision04/report.json), and
[preview contingency tables](revision04/preview_binary_scores.csv).
The [independent arithmetic check](verification.json) covers the final reduction.

## Findings

The native controller follows the existing 59.1655 m Mars route for 1,052.595 s.
The recorded physical plant is Gazebo Harmonic/DART. Native N combines scheduled
LQR, momentum-based contact inference and constant-velocity/local-plane drive
preparation up to 120 ms. Cruise is 0.06 m/s; initial shaft is −1 rad and yaw
60.2551 degrees with free heading. Live belt limits are 0.6 m/s; the gains retain
0.3 m/s design templates. The complete original demonstration passes 7/12
application checks; this reduction changes neither that result nor the controller.

Across all 210,520 logged 5 ms rows, 210,013 have both measured and inferred
total drive-family load above 0.05 N. On those rows, equivalent-contact-point
RMSE is **2.110 mm**, median **0.075 mm**, and 95th percentile **4.019 mm**.
Dominant-family agreement is **98.808%**. This includes long dwell periods:
within ±120 ms of a physical dominant-label change, agreement is **92.839%**
over 42,035 rows (including thresholded no-support rows). The corresponding
both-loaded point RMSE is 3.537 mm over 41,528 rows. A small position error does
not guarantee a correct drive assignment: 1,040 rows have point error below
5 mm while assigning the wrong dominant family.

| Actual dominant family | Sample count | Recall |
|---|---:|---:|
| Shell A | 84,041 | 98.978% |
| Shell B | 98,577 | 98.792% |
| Belt A | 11,501 | 98.783% |
| Belt B | 15,894 | 98.031% |
| Total load ≤0.05 N | 507 | 0% |

Four-family macro recall is 98.646%; all-row five-class accuracy is 98.570%.
The observer never reports a total load below this threshold in this episode.
The 507 rows are **thresholded saved solver-load gaps**, not proven airborne
episodes. The full 5×5 confusion table preserves them; the compact plot shows
the four loaded families and labels its both-loaded sample population.

Preview scoring uses **5,263 nonterminal origins at 200 ms spacing**, selected
from the full-movie map. The separate 600–630 s diagnostic clip is excluded to
avoid oversampling the already-known transient. The full map also contains one
unheld terminal row, which is excluded. Four families yield 21,052 valid queries.
Each family is scored at its own native chosen horizon, 7.5–120 ms, against the
nearest actual 5 ms load sample (maximum alignment error 2.5 ms). These are
correlated queries from one episode, not independent trials.

The most informative subset starts with that family physically unloaded. Of
15,669 such queries, **282 become loaded by the selected horizon**:

| Information held or predicted | Newly loaded detected | Recall | False positives | Precision |
|---|---:|---:|---:|---:|
| Current geometric exposure, held | 27 / 282 | 9.57% | 22 | 55.10% |
| Native future geometric exposure | 122 / 282 | 43.26% | 68 | 64.21% |
| Current inferred load, held | 151 / 282 | 53.55% | 233 | 39.32% |

Thus geometric lookahead anticipates more newly loaded families than holding
the current geometric exposure. Current inferred load has higher recall but
substantially more false positives. This does **not** establish a uniformly
superior contact predictor. Across all queries, future geometric exposure has
97.96% precision and 86.68% recall, whereas inferred-load persistence has
92.05% precision and 97.29% recall. At a 1 N physical-load threshold the new-load
preview result is 122/284 (42.96%) with 68 false positives. The full tables also
include current-truth-load persistence as an explicitly privileged baseline.

Separately, all 5 ms preparation weights cover 980/1,173 (83.55%) physical
loading onsets with four unloaded samples before and four loaded samples after
the onset. A hit requires a positive saved preparation weight while physically
unloaded within the preceding 120 ms. The earliest positive sample **within
that bounded window** has median lead 95 ms on hits; this is not the time the
warning first began. The event table retains every qualifying onset. This
descriptive coverage is supplemental: it does not give a no-preview causal
comparison or establish tracking improvement, and threshold chatter remains.

## Meaning and limitations

The observer uses ideal recorded state and the preceding input/state increment.
Physical truth is the most recent 1 ms Gazebo solver PostUpdate contact, while
the observer wrench is filtered over a different signal history. We compare
same logged timestamps and fit no artificial delay; these are not identical
force sampling operators. Pressure-weighted equivalent points can lie inside
the mechanism and do not identify individual pressure peaks.

Native preview predicts virtual **exposure geometry** under constant current
velocity and the estimated local plane, not future pressure/load, terrain or
contact probability. Preparation weights are command blends, so Brier scores
or probabilistic calibration would be inappropriate. The analysis scores the
relation between exposure and later physical load; it does not redefine the
controller's output. Future truth is read only for scoring. I-115 reconstruction
parity is provenance evidence, separate from the new physical-comparison metrics.

No sensor-noise robustness, nonlinear region of attraction, hardware accuracy
or causal preview benefit is established. The resulting decision is to present
contact assignment and anticipation tradeoffs, and propose a matched preview
on/off study before making a tracking-benefit claim.

## Provenance and reproduction

Final exact source is [executed_analyze-poster-contact.py](revision04/executed_analyze-poster-contact.py);
the maintained entrypoint is
[scripts/analyze-poster-contact.py](../../../../../scripts/analyze-poster-contact.py).
The [registration](revision04/registered_before_analysis.json) binds both old
NPZs and the analysis source by byte size and SHA-256. The
[manifest](revision04/artifact_manifest.json) binds every final output. Dense
NPZs remain local under the original `results/` paths; compact counts, quantiles,
event tables and plots are tracked here. No new raw trajectory is created.

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/analyze-poster-contact.py \
  --output results/poster_contact_reproduction_new
.venv/bin/python docs/iterations/2026-12-01/poster-control-analysis/contact/verify.py
```

The first saved output and exact source remain at this directory's top level.
Its plot said “5,264 uniform origins”, although one was the unheld terminal row.
[Revision 02](revision02/report.json) adds the correct 5,263 scored-origin count
and corrects that caption; numerical reductions do not change. Revision
03 adds false-positive counts to the bars so the recall tradeoff stays visible.
Final revision 04 derives figure counts from the report instead of hardcoding
them, following independent review; plotted values and numerical results do not change.
All prior plot/source files are retained. The only earlier console setup warning
was a zero denominator for an all-negative persistence baseline's precision;
the saved implementation reports `null`, not NaN, for an undefined ratio.
Nearest-sample tie handling was made explicit in the first saved analysis;
its authoritative counts differ by one query from exploratory console rounding.
