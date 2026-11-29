# I-100 — belt-B feedback cancellation during one transfer

This is an isolated causal probe, not an adopted control policy. On the original
straight −1rad/yaw113° run, remove only the belt-B LQR output during control
indices4118–4199, representing[20.590,21.000)s. The earlier shaft/shell reference
burst remains unchanged. No new contact classifier, pressure truth or terrain
information enters this decision.

The original feedback executes once and supplies the unchanged `K`, error and
raw `-K e` ledger. A separate five-input delta has only
`delta[4] = -native_lqr_command[4]` in the window. Thus belt B retains equilibrium,
rolling and support feedforward, to floating arithmetic tolerance. The three
motor torques, belt A, targets, normal/observer history and gains are untouched
at the same state. Outside the window, return a literal native command copy;
even an addition of zero is avoided for exact-prefix signed-zero parity.

The extra component is a belt **speed** delta in m/s, not an added motor torque.
The output then passes through the original synchronizer, heading, fade and
clipping. Incoming preparation may replace some/all of this removed primary
contribution when it believes the drive is unloaded. The sidecar logs the
recorded preview target/weight, actual post-sync command, effective delta
`(1-weight)*delta`, later stages and final native clip. This is recorded-target
algebra, not a second preview or a dynamic counterfactual replay.

Restoration at21s is abrupt. Record its command step, balance response, 50ms
root acceleration and later goal rotation over the full45s run. No command-slew,
passivity, closed-loop stability or broad improvement guarantee is claimed.
A favorable isolated result would justify a separately registered
configuration-based policy trial; it would not automatically adopt this gate.

The feature adapter exposes `FeatureAdapter(controller)`,
`command_context(velocity)`, `finish(info)` and `validate(...)`. Core sources,
defaults, gains and physical input caps are not edited. The intended N/Z pair
uses original45s reference, B060 operating caps and all20–24s 1ms contacts for
diagnostics. Root must authorize physics after runner/evaluation registration.
