# I-101 — reject an equivalent reference-command rewrite before a new trial

**Status: completed source/existing-log audit; no physical experiment or new
controller is implemented. The proposed scope explanation is rejected here.**

One proposed straight-path change was to keep every reference/cache/nominal
state native and add the reference-limiter effect as an explicit command delta.
At a fixed state this is algebraically the same pre-sync torque as I-95 R.
It would be a meaningful new controller only if R's reference-state mutation
also reached another command consumer in this case.

Two independent reviews find that this mechanism is absent in the actual
saved R run. All9001rows have inferred contact and drive fade=1. There are no
dropout rows reusing a modified held reference and no fade-damping consumer of
the modified velocity. Forty-four reference-modified rows span20.430–20.815s.
The rolling shaft-angle error is replaced by position/radius minus pitch;
both shell-angle errors are zero. Nominal material-joint integration therefore
does not reach feedback here, and preview uses measured state/records/plane.

The proposed command rewrite differs from the recorded command by at most
about1.19e-14 from matrix-operation order;8959/9001rows are byte-identical.
A different physical rollout caused by such rounding would not establish a
repaired internal-state mechanism. Do not run or present this equivalent
rewrite as a new fix for the later32s acceleration. Preserve the rejected
proposal and choose a materially different intervention.

Existing-data source/registration/reports are local at
`results/reference_command_scope_20261129/` and
`results/reference_state_scope_20261129/`; compact snapshots accompany the
new reference study. No new simulation or trajectory-performance claim.
