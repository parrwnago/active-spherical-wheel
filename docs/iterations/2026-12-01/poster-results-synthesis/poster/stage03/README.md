# I-119 — proposed results-column replacement

[Results column PDF](poster_results_column.pdf) · [Editable SVG](poster_results_column.svg) ·
[PNG preview](poster_results_column.png)

[Separate methods/theory box PDF](methods_theory_box.pdf) · [SVG](methods_theory_box.svg) ·
[PNG](methods_theory_box.png)

The results column is 7.6 × 14 inches, with three panels in descending emphasis:
measured recovery with two illustrative trajectories; contact-estimator
accuracy; and the preview recall/false-alarm tradeoff. The local LQR cost and
Lyapunov identity belong in the separate methods box. The local ellipse remains
supplementary evidence rather than the main recovery claim.

The first panel shows the shell-A initial roll/pitch grid, while its inline
counts retain shell B and both belts. The 299 successful tilt episodes are a
subset of 321 valid tilt episodes; 22 remain upright but unsettled and three
startup failures remain invalid. The settling-time median and 95th percentile
are conditional on the 299 successes, using the first time all four declared
criteria remain satisfied through the recorded 10 s horizon. Four nominal
holds are included, as in the original tilt study. The two example histories
are selected after outcomes by the preserved I-117 rule; they do not establish
a causal explanation of the difference. Their original raw-array hashes are
checked before rendering.

The contact point RMS and 95th-percentile errors use 210,013 both-loaded rows.
The label-accuracy bars use **98.57% across all 210,520 rows** and **92.84% across
42,035 transition-window rows**, using the same support-label definition,
including no support. The earlier **98.81%** remains correct for the different
both-loaded population and remains supporting data in `displayed_values.json`.
This denominator choice changes the displayed comparison, not the underlying
estimator or any recorded outcome. Low load means thresholded simulator load;
it is not proof of physical flight.

Preview percentages are recall of future activations in sampled currently
unloaded parts, not overall accuracy or contact probabilities. The figures
retain all three baselines and false-alarm counts. The samples are correlated
queries from one Mars episode. No matched preview-on/off control intervention
has been performed, so no causal control-performance benefit is claimed.

No new physical simulation or controller/estimator change was made for these
figures. All numeric values come from preserved I-116/I-117 reports and the
I-119 supplemental audit. The displayed model uses flat-ground Earth gravity
for recovery and ideal simulated motion measurements for contact estimation.

## Evidence and reproduction

[Displayed values and source bindings](displayed_values.json) ·
[Registration before rendering](registered_before_rendering.json) ·
[Exact source](executed_build-poster-results-synthesis.py) ·
[Artifact hashes](artifact_manifest.json) · [Revision receipt](revision_receipt.json)

From the repository root, render into a fresh directory:

```bash
.venv/bin/python scripts/build-poster-results-synthesis.py \
  --output results/poster_synthesis_reproduction
```

Stages 01 and 02 are preserved. Stage 02 applies the common-definition all-row
label comparison and increases the space below the preview axis label. Stage 03
explicitly states the nominal other initial physical states and names held
geometry as the comparison in the preview heading. Stage-02/03 displayed values
are exactly equal except the executed-source binding. No recovery, preview,
theory or trajectory data changed. This README and the revision and delivery
notes are later reading records outside the original generated inventory.
