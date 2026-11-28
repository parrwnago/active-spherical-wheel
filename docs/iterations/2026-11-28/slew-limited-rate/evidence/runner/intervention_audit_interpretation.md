# I-88 supplemental intervention audit

Completed saved-record audit; no controller, observer, preview or simulator was executed. All final-world-reference, native-angle/nonangular/cache and command-ledger checks pass. The source and exact preread bindings remain unchanged.

The S reference reaches **24.1235 degrees/s**, with maximum adjacent WORLD-reference slew **150.0000 degrees/s²** over nominal5ms. Projection limits108 active rows. No active raw60degree/s cap events occur. The finite-horizon magnitude bound and exact endpoint/outside-zero checks pass.

The state has a small current-desired-up component, maximum0.00124708rad/s(0.07145degrees/s). This was permitted and recorded: a fixed-world rate state is not forced onto the changing up-tangent plane, because that extra equality could destroy simultaneous slew/end-stop feasibility. Body-coordinate sampled slew reaches151.37degrees/s² because the actual body frame rotates; the registered bound applies to WORLD reference increments. Neither bound constrains physical robot angular acceleration.

Same-state PRE-sync contribution K_omega*omega peaks at[1.2513,0.7405,0.3686,0,0], in motor-torque/motor-torque/motor-torque/belt-speed/belt-speed units. Its maximum5ms step by channel is[0.05304,-0.03261,-0.01721,0,0]. The decomposition

`delta(Komega) = K_current*delta(bodyomega) + deltaK*bodyomega_previous`

closes to2.88e-16. At the maximum-norm step105.680s, shaft contribution is0.0530383Nm from the rate-change term; the shaft gain-change term is exactly0. The other motor channels have smaller opposing gain-change terms. These are algebraic contributions at the actual S state and native angle/holding/gain, not independent physical causes or a post-synchronization counterfactual.

Actual window steps (including the final release row) are mixed:

| Maximum absolute5ms applied step | N | S |
| --- | ---: | ---: |
| Shaft |0.116918Nm|0.092635Nm|
| Shell A |0.018647Nm|0.057560Nm|
| Shell B |0.007948Nm|0.025694Nm|

All requested commands remain unsaturated over the0.900s held window. A world-reference slew guarantee therefore does not imply smaller actual command steps in every channel, a torque-slew bound or improved physical tracking. Physical outcome/acceptance belongs to the separately registered primary evaluation. This audit adds no new physical trial or test count.

[Exact report](intervention_audit_stage01/report.json) retains source/input timing, component peaks and simultaneous decomposition vectors.
