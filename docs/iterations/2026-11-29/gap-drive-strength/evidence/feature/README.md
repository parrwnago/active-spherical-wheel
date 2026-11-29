# I-97 fixed extra drive-strength probe

Implemented and preflight-tested; no physics has run at this source freeze.
The parent campaign owns physical launch and evaluation. No production source,
controller default, motor cap or estimator hold is changed.

The trigger uses I-95 G's observable two-rim-stall conditions and 0.25 s dwell.
Unlike G, this feature adds no posture offset. Its sole new control term is
three motor torques after the one native feedback call, before native
synchronization, fading and final clipping:

`target_j = envelope * (0.10 * input_bound_j) * tanh((reference_rate_j - measured_rate_j)/0.20)`.

Budgets are [0.15,0.06,0.06] N m under the original [1.5,0.6,0.6] N m joint
caps. The positive diagonal static rate-error map has the requested tracking
direction. The 0.20 rad/s scale is a declared diagnostic sensitivity, comparable
with the recorded modest shaft references; it is not a motor rating. A null
result tests only this conservative amplitude/duration.

The quintic rise is 0.5 s, full-target hold at most 1.0 s, return 0.5 s, with
one attempt per policy reset. Rim release, recovered travel, stop/reversal,
support loss, 13° body tilt, 0.8 rad/s angular speed or a native pre-sync request
at its physical bound requests return. The numerical limit tolerance is 1e-12;
there is no 95% saturation threshold. Return starts from the previously
delivered extra vector and fades it, rather than immediately replacing its
direction with the new reference.

The extra has a component slew limit of `1.875*budget/0.5s`. Total pre-sync
physical headroom has priority and may force a faster reduction. If native
pre-sync demand is already infeasible, the new term is zero and the native
fallback is recorded; this does not make the native demand feasible. Smooth
target, slew-limited term, headroom projection and actual delivered extra remain
separate diagnostics. Slew/return memory can briefly oppose the instantaneous
rate error, so no passivity, full-command slew or stability guarantee is claimed.

`FeatureAdapter(c)` provides `command_context(velocity)`, `finish(info)` and
`validate(info,xy,acceleration,diag)`. The exact native `-K e`, support and
feedforward components remain intact. A new sidecar
`extra_presync_command` must be included in total-command closure; it is never
hidden in an LQR or synchronization field. All original references, gains,
errors and normals are captured and checked unchanged at the insertion point.

Final source and 20 focused contract results are preserved in
`frozen_stage01/receipt.json`. The tests cover eligibility, timing, pulse/return,
one-attempt behavior, bounds, slew and its headroom override, explicit infeasible
fallback, stop/reversal/safety/recovery, repeat/reset/no-alias behavior and the
new component's exact integration ledger. They do not establish physical
performance or represent a full repository test run.
