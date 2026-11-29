# Research presentation notes — 2026-11-29

**Latest: I-97 torque-only boost has little benefit; I-98 confirms sideways actuation.**
[Combined PDF and gap video](gap-drive-strength/README.md),
[signed command/force audit](sideways-command-audit/README.md).
Two valid45s gap recordings match native all79 fields and preserve source/caps.
The delivered extra torque shortens the stall10.285→10.205s; only the two
benefit checks fail, while nine other paired checks pass. Native feedback
largely counters the extra shaft torque at29/30s. Reject this fixed conservative
pulse; do not generalize to every stronger/longer command or motor capacity.
No full133s arrival/settling or default change is claimed.

I-98 reuses existing N/R straight logs, with no new physics. Body-reference
cross velocity is zero, but opposing shaft/shell rolling targets contribute
±0.875m/s at20.585s. Early nonzero force is shell-only; during later transfers,
belt commands/forces can act toward departure. At20.8s itself the last solve
has zero belt force and shell/body rotation explains current motion. Retain
all1ms force rows including zero-normal tangential rows. Do not claim belt
innocence or causal percentages for belt/terrain from one snapshot.

The original proposed questions and authorization notes are retained below.

**Original I-97 proposal and design approval:**
[Gap command-strength question and straight-event qualification](gap-drive-strength/README.md).
The user suggests insufficient speed/torque at the gap. The existing native
stall is unsaturated; available torque is not fully requested. Higher command
strength and approach momentum remain distinct hypotheses from a higher motor
capacity. Earlier control changes shorten the pause using the same caps but
fail later recovery. The gap remains unresolved.

For the straight departure, the amplified reference burst precedes recorded
belt pressure, but belt loading and commands overlap later in the event.
The demonstrated reference contribution does not exclude belt or terrain
effects. No new physics, numerical reduction, tuned threshold, controller
implementation or acceptance claim accompanies this clarification. I-95/I-96
negative decisions and the selected native baseline remain unchanged.

The user subsequently authorizes I-97's initial bounded torque-boost probe.
Use10% of existing joint torque bounds, rate-error scale.20rad/s, .5s rise,
1s activity/.5s return and one observable-stall attempt per reset. Retain
native posture/estimator hold/gains and actuator caps. Freeze exact source and
criteria before matched native/E physics; prefix45s alone is not goal acceptance.

**I-98 is a separate read-only audit in preparation.**
[Sideways commands, measured motion and contact forces](sideways-command-audit/README.md).
Check the user's belt/shell hypothesis directly; a high-level path reference
does not exclude lateral individual-drive or balance commands. No result or
force-level causal attribution is assumed at registration.
