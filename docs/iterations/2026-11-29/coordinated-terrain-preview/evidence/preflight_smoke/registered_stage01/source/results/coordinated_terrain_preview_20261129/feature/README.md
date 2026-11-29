# I111 coordinated tilt/rate/rolling reference experiment

Implemented opt-in reference adapter only. Physical episodes require a separate
root GO after exact source/tests/protocol freeze. Original core/defaults,
LQR bank, momentum observer, support locator and native current holding rule
remain unchanged. This is kinematic reference coordination and shaping, not
certified dynamic planning or stability.

**C** takes the complete native equilibrium-relative tilt from the incoming
qref. It retains the equivalent-contact/rim offset; it does not substitute a
terrain facet normal. The existing TiltReference cascade shapes that whole
tilt at tau=.08s, maximum chart speed15deg/s, activation0 and native28deg disk.
Its rate comes from the generator state, without differentiating the noisy
observer target. C receives no ideal map provider and performs no map queries.

**P** uses exactly the same generator after adding only a map-derived contrast:
terrain-only tilt at nominal path(t+.5s) minus terrain-only tilt at nominal
path(t), radially capped at2deg. The ideal provider owns independent copies
of the analytic I109 terrain and planned route. It reads no future physical
pose, motion, contact, load or slip. At zero contrast the current native tilt
is selected directly; C/P reference/command prefix equality is tested. The
actual initial bank map and its.5s nominal future station are both flat.

The shaped quaternion is q_equilibrium*q_tilt. Its chart rate is converted by
the existing SO(3) left Jacobian into spatial angular velocity, then its
component parallel to desired-up is removed. Equilibrium rotation maps this
minimal desired-up rate into world coordinates; ACTUAL body rotation maps it
to the feedback body's angular-rate coordinates. Current yaw remains free.
This is not the complete derivative of the reference quaternion including
the carried actual yaw. Both used quaternion and minimal rate are recorded.

At each current observer-inferred contact, rolling references satisfy the
worldXY equation

`J_drive * drive = -v_reference_XY - J_body_rotation * omega_reference_body`.

The source-native preference scale[5,5,5,.3,.3] and rcond1e−7 give the ordinary
least-squares solution. Only if that solution exceeds numerical reference
bounds[20,20,20rad/s,.6,.6m/s] is bounded scaled least squares used. Residuals,
active bounds and solver status remain explicit. A solver failure uses a
declared bounded clip fallback and MUST invalidate numerical coordination
acceptance. Bounds/residuals do not guarantee feasible forces, dynamic motion
or bounded physical acceleration. There is no added acceleration/slew law.

The one original locator result supplies records; it is not called again.
The one original terrain feedback call receives the USED quaternion, angular
and rolling rate references, and belt feedforward. Its normal/load arguments
are unchanged: current20/200ms filtered control normal drives holding torque,
gain routing, vertical reference and preview plane. No future holding torque
is applied on current flat ground. Used references/feedforward intentionally
remain in the native held cache and `_vref`/after_step propagation. Dropouts
hold the previous used drive references and report no active rolling equation.

Raw incoming qref/qvel/feedforward are saved before mutation. They reflect
the candidate's current state and history, not an independent N trajectory.
A pure same-state raw error/pre-sync feedback shadow is logged without a
second controller/observer update. It is not a raw final native command because
native preparation could differ. Actual component/error/gain/command ledgers
remain USED. `finish` explicitly corrects reference_quat to USED because the
native command copies that one diagnostic before calling feedback. Raw/used
prevertical and postvertical references remain separately identified.

C−N combines shaping and reference coordination. P−C is the additional ideal
preview information effect under the same generator; it is not a camera test.
The earlier I85 extra-only lean/rate and I87/I88 rate-only trials remain
distinct unsuccessful candidates. No result or adoption follows from contracts.

Eight focused contracts cover independent up-vector derivatives/body frames,
nonzero body-rotation rolling cancellation, bounded infeasible residuals,
zero-contrast C/P bit-exact reference/command prefix, used-quaternion reporting,
current holding/gain/cache/dropout isolation, provider information boundaries
and explicit solver-failure reporting. Tested development snapshots and output
remain under development; repeated stages are not added as disjoint counts.
