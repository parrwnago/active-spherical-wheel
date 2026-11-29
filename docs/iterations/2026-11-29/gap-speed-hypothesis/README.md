# I-106 — is the gap stall simply insufficient speed?

**Completed read-only audit; zero new physical episodes or controller changes.**
[Readable facts](evidence/reading_stage01/FACTS.md), [numeric report](evidence/completed_stage01/report.json),
[plot](evidence/completed_stage01/gap_speed_audit.png) and [plot PDF](evidence/completed_stage01/gap_speed_audit.pdf)
compare the original native run with I-94 release, I-95 posture, I-97 torque boost
and I-99 coordinated-normal recordings. The five planned XYvelocity/path arrays
are exactly equal; the20–27.9s approach speed statistics are identical.

At27.9s native already travels34.993mm/s, above its24.500mm/s desired speed.
By28.115s it slows below1mm/s. This does not isolate impact/friction/control as
the initial braking cause. At35.4s desired21.478mm/s contrasts with actual
0.000120mm/s, but its new motor torques use only2.09%,9.71%,36.50%of the caps;
there is no native clipping in the45s prefix. Both rims are correctly loaded
and belts are inactive. Raising a cap alone leaves that unsaturated command
unchanged; usable travel authority is different from scalar torque headroom.

Shaft/hemisphere speeds are feedback reference states, not direct motor-speed
commands. Those motors receive combined balance/motion/feedforward **torques**;
belt outputs are speed commands. Conflicting balance and motion objectives can
leave a rate error without reaching a torque cap. I-97's small extra torque
starts **after** the stall and is largely countered by native balance feedback.
It does not reject higher approach momentum. Other transfer/normal treatments
escape sooner at unchanged planned speeds and caps, with their prior regressions
retained. A consistently retimed faster-approach comparison remains untested.

The plot uses the same physical clock, not progress alignment. State precedes
the newly emitted input. These dependent closed-loop histories and last-solve
pressures do not assign causal force percentages or prove a permanent jam.
No new acceptance gate or adoption decision is introduced.

## Simulator label correction

[Recorded/current backend evidence](evidence/reading_stage01/backend_evidence.json)
identifies **Gazebo Harmonic(gz-sim8.10.0), DART6.19.5 via gz-physics7.5.0,
ODE collision**. “Classic” in older prose was a documentation label error.
All five recorded summaries identify Harmonic; old closed artifacts remain
untouched. This correction changes no simulation or numeric result.

## Exact sources and reproduction

[Registration](evidence/registered_stage01/registration.json), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), [source manifest](source_manifest.json)
and [curation receipt](curation_receipt.json) bind the analysis and inputs.
The pre-registration print-syntax failure and reading-metadata setup correction
are preserved separately; neither ran a physical trial or changed the metrics.
Relocated evidence Python is a read-only learning copy; imports/path calculations
require its original repository/result location.

With the original frozen source and existing archived input paths restored,
run from the repository root into a fresh output directory:

```bash
.venv/bin/python results/gap_speed_hypothesis_20261129/audit.py --help
.venv/bin/python results/gap_speed_hypothesis_20261129/audit.py \
  --output results/gap_speed_hypothesis_20261129/reproduce_01
```

This only hashes and reduces saved data; it does not launch Gazebo. Do not
rerun `--register` over the closed registration or overwrite a prior output.
For source browsing without touching the working controller:

```bash
mkdir -p /tmp/i106-source-review
tar -xzf docs/iterations/2026-11-29/gap-speed-hypothesis/exact_sources.tar.gz \
  -C /tmp/i106-source-review
```

Restore `registered_audit_source/` files to their original repository-relative
paths in a **separate checkout** for reproduction. The dense N/I94/I95/I97/I99
precision and sidecar files are not duplicated here: exact paths/hashes are in
the registration and original studies' raw archives. A compact checkout alone
is not a complete simulator/data restoration. Prior full-route and safety
results remain authoritative; this audit does not turn rejected candidates
into accepted ones.
