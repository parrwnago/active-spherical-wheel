# Root cross-check of I-106/I-107

The [final selected arithmetic report](stage03/report.json) agrees with the
original native NPZ data for gap speeds/torques at27.9,28.115,35.4s and belt
steps/components/loads at20.605,20.925,21s. Source and input hashes are bound
before arrays are opened and checked again afterward. No new physics,
controller/observer replay, full force reconstruction or full repo test run.

The first lookup searched only the report's snapshot list, missing20.925s
in its largest-step list. [Original source](stage01/source.py),
[registration](stage01/before_arrays.json) and [failure](stage01/failure.txt)
remain intact. Stage02 includes both lists and passes with unchanged numeric
tolerances/data. Stage03 adds a required fresh output-directory argument and
passes the same arithmetic. These are successive versions of one selected
cross-check, not separate experiment counts.

From the repository root with the original dense inputs restored:

```bash
.venv/bin/python docs/iterations/2026-11-29/verify_gap_belt_followup.py \
  --output results/reproduce_i106_i107_root_checks
```

Use an unused destination. [Manifest](manifest.json) hashes each evidence copy;
the source paths and original input hashes remain inside each stage's binding.
The reading copies do not replace missing dense rollouts.
