# I-108 S: a diagnostic belt-B handoff candidate

Implemented opt-in adapter only; original core/defaults/gains/observer/preview
are untouched. This feature directory alone is not a completed physical result.
The frozen outer protocol and outcome determine whether a trial ran.

The policy is inactive before rounded control index4000(t20s), preserving the
native requested/applied/clipping arrays byte for byte. From index4000 onward
through the45s terminal sample, it changes only belt B/index4 after the one
native command and preview. There is no artificial24s restoration edge.

Let f be belt B's fraction of inferred total support, and w its native preview
blend. The existing preview supplies matching target m when w>0 OR f>=.05;
otherwise m=0. A missing/degenerate target instead uses native-applied B as
desired, while retaining slew limiting and updating the load state. Invalid
nonfinite/out-of-bounds/duplicate targets and invalid control clocks raise.

Load target alpha*=clip(f/.05,0,1). Alpha is zero on the first enabled row;
subsequent updates move toward alpha* by at most dt/.120, with no reset on
support chatter, geometry withdrawal or matching fallback. Desired belt B is
(1-alpha)m + alpha*native_applied_B. It is then clipped to the intersection of
the original physical speed bounds and actual preceding input B±3dt. dt=.005,
so the maximum change is.015m/s each held control step. The source of preceding
speed is always plant.last_input, not an internally remembered requested speed.

The3m/s² slew and120ms transfer are numerical study assumptions, not measured
motor limits, a new dynamic contact forecast or stability guarantees. S tests
the combination of matching, load-weight transfer and final slew; a comparison
cannot attribute a result separately to those three components.

`FeatureAdapter.finish(applied, info)` returns `(used_applied, info, diag)`.
Raw native requested/applied/clipping are retained in the sidecar. Native
component fields, feedback inputs and joint/A-belt channels remain unchanged.
Only info.requested[4] becomes the final bounded used speed; the separately
declared handoff_command_delta closes that output ledger. B's new clipping
delta is zero, and raw native clipping remains visible. Actual candidate input
must reach both physical plant and state mirror/observer through the runner.

Ten selected stateful contracts pass, including actual-previous-input scope,
chatter, withdrawal/reversal, caps, enable boundary, fallbacks, untouched
consumers/joint clipping and real-valued reconstruction roundoff. The earlier
nine-contract source/output is retained under development/tested_stage01;
the counts overlap and must not be added. No physical trial is implied by
those contracts. Root review/source freeze precedes any authorized runner GO.

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q \
  results/belt_handoff_continuity_20261129/feature/test_feature.py
```
