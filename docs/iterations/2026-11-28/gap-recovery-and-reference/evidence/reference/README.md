# I-95 reference-effort feature

This opt-in feature changes only the three rolling joint-rate references used
by native feedback. It does not change the gain bank, measured-rate damping,
body/position targets, observer, holding torque or belt feedforward. Production
defaults and existing core files are unchanged.

For the current state and scheduled gain, write the pre-synchronization command
as `u(a) = u0 + a K_joint r`, with `0 <= a <= 1`. Here `r` is the native joint
reference and `u0` is the command with that reference contribution removed.
`u0` retains measured joint-rate damping and all remaining feedback/feedforward.
Intersect the five command-bound intervals and select the largest feasible
scale, subject to a declared 20 scale-units/s recovery toward the native target.
Immediate scale reductions and feasibility-required increases take priority.

If no scalar can satisfy every input bound, the feature returns the native
reference and explicitly records the infeasible-family fallback. It cannot
repair every saturated balance command by reducing travel references. Final
clipping remains necessary. There is no claimed joint-speed/acceleration limit,
total command slew limit, electrical-effort model or stability guarantee.

The adapter reconstructs native gain/error/input algebra read-only, modifies
only `vref[6:9]`, then calls the original feedback once. Returned error, gain,
LQR command and used-reference records therefore describe the actual native
feedback evaluation. The raw allocation diagnostic is restored explicitly,
because native code constructs that field after the mutable reference passes
through feedback. The sidecar records both raw and used references.

Native preview targets are bounded and its blend is convex; feasible pre-sync
commands remain bounded through that blend. Unloaded damping can add a separate
contribution, so actual final requested bounds are checked and logged, not
assumed from the pre-sync proof.

## Completed prephysics checks

Ten final pure contracts pass: exact unchanged references, coupled gains and
all five bounds, opposing signs, infeasible-base cancellation, infeasible-family
fallback, recovery and feasibility priority, timestamp/input validation and a
tolerance-width interval edge. Earlier nine contracts overlap these ten.
The earlier source is preserved under `development/stage01/` before correcting
that numeric edge and adding integration validation/raw-diagnostic repair.

The registered saved-state action audit examines all three straight and eight
starts. This is not a new trajectory or a prediction after commands change:

| Native saved case | Modified rows | Recorded clipping rows | Shadow clipping rows |
| --- | ---: | ---: | ---: |
| Straight -1.0 |31|29|13|
| Straight +0.3 |8|2|0|
| Straight +0.9 |0|0|0|
| Eight -1.0 |0|0|0|
| Eight +0.3 |21|144|139|
| Eight +0.9 |4|135|134|

No newly clipped shadow rows occur. Straight -1 first changes at 20.430 s,
the known reference-burst cluster. At 20.585 s the raw shaft/shell-B targets
26.056/-91.896 rad/s become 2.789/-9.837 rad/s, matching the current command
headroom rather than an arbitrary speed cap. Thirteen other straight rows have
no feasible scalar solution. The remaining eight clipping is mostly outside
this feature's ability to repair.

In eight +0.9, first action is 103.615 s, after the known lateral onset near
102.760 s. This isolated policy cannot prevent that earlier departure. Its
initial live test therefore targets the proven straight reference-burst problem;
it is not presented as a universal deviation fix.

Source/input registration, complete numerical report and reduced signals are
under `saved_action_stage01/`. Physics remains the root runner's responsibility;
no physics process was launched by this component task.
