# I-109 S0: identical I-108 handoff law, enabled from row zero

The original I108 source/settings remain immutable. This thin adapter inherits
that exact implementation and verifies its adapter, handoff and settings hashes
against the I108 frozen registration before loading. The only changed control
parameter is enable_control_index:4000→0. Iteration/variant/scope metadata is
updated explicitly to I109/S0. All other settings, matching/load/alpha/final
slew logic and channel isolation are inherited unchanged.

The new study starts on independent simple terrain fixtures; retaining an old
Mars-event20s enable gate would arbitrarily disable most of their motion.
Row-zero activation makes this a complete run comparison. Alpha remains zero
on the first enabled row, then moves at mostdt/.120 toward inferred belt load
fraction/.05. The final belt-B output remains within the actual preceding
input±.015m/s per5ms and original amplitude bound. These are numerical study
assumptions, not a measured motor model or stability guarantee.

Three new scope contracts verify the exact allowed setting difference,
initial-row activation/actual-input slew and a200-row equality sequence against
the inherited law supplied with the same new settings. The prior I108 stateful
contracts are preserved separately; repeated counts must not be added. The
runner-created untested prototype is retained in development before adding
the S0 label and explicit source guard. No physical episode is implied here.

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q \
  results/simple_terrain_handoff_20261129/feature/test_feature.py
```
