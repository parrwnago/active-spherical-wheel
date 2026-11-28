# I-87 supplemental intervention audit

[Registered same-state algebra report](intervention_audit_stage01/report.json)
is complete. This audit runs no physics, controller, observer or preview and
adds no new test count. It changes no canonical runner/policy or closed data.

The implemented intervention is present: R's actual feedback angular reference
matches the sidecar exactly, stays zero outside the registered window and
reaches the 60 degrees/s bound. Four active-window raw-rate samples exceed the
bound in R, versus zero in N. The much larger full-route raw-cap counts (R858,
N859) are diagnostic-only because the policy is inactive during most of them.
They must not be described as applied intervention cap events.

The original target quaternion remains unchanged at each arm's current state.
Stored rolling references, the ordinary reference velocity and all nonangular
feedback-reference coordinates remain native. In particular, the cached held
reference equals the native reference at every recorded row; the feedback rate
does not leak into later dropout rolling-reference holds.

At the actual R state and fixed actual K/native angle/holding/rolling terms,
setting only the desired angular rate to zero gives an exact algebraic
counterfactual BEFORE synchronization, fade and clipping. The difference is
`K[:,12:15] @ omega_used`, with maximum arithmetic residual4.44e-16. Its largest
absolute channel contributions are [3.209,2.034,1.029,0,0] in [N m,N m,N m,m/s,m/s],
at roughly105.62–105.635 s. These contributions are larger than some actuator
bounds individually, but **the actual summed request remains unsaturated**.
Other actual-R feedback terms oppose them. There is no requested clipping in
either arm's180 held commands over the0.900 s diagnostic window.

These are component magnitudes and an exact command decomposition, not a
partition of physical causes. The counterfactual stops before synchronization;
the changed command naturally passes through the unchanged native preparation,
fade and clipping algorithms. No counterfactual final applied command is
claimed. R-minus-N at equal clocks includes changed closed-loop states and
normal/reference history, so it is not this same-state calculation. Physical
recovery benefit or regression must be assessed in the separate matched-run
evaluation.
