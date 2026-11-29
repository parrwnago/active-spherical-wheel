# I-98 — did the belt or shell command sideways motion?

**Status: completed existing-log audit; no new simulation or controller change.
Both individual sideways targets and later belt involvement are present.**

The user asks whether the motors commanded the observed straight-path
departure. A path-aligned body-velocity reference is different from individual
drive references, balance feedback, actual drive motion and contact forces.
Individual contributions can point sideways while their intended sum follows
the path; torque clipping or imperfect tracking can disrupt that cancellation.
This is a mechanism to check, not a result assumed before the audit.

Use I-95 straight -1.0rad native N and reference-corrected R, original yaw113°,
same45s schedule, map, model/gains and .60m/s belt operating cap. Bind I-91 N
for exact native comparison. Analyze fixed20–24s and snapshots20.8/22.4s.
Separate cluster control holds[20.430,20.590) from transfer[20.590,21.000),
including the complete hold of the20.585s largest reference pulse.

Reconstruct inferred-contact Jacobians and native rolling references from
saved state/wrench and known geometry. Project into the original straight
path's tangent and signed cross direction. Keep net requested body motion,
individual reference contributions, actual joint/body motion and preceding
held belt commands separate. Decompose LQR into reference and measured/state
terms in their actual command units. A torque is not a velocity; do not map
motor torque directly through a kinematic Jacobian as though it were a rate.

The I-95 captures provide4000 one-millisecond solves20–24s per arm. Preserve
admitted and rejected contact records distinctly, including zero-normal rows
with nonzero tangential force. Integrate signed lateral contact impulses by
family, retaining positive/negative parts so net cancellation stays visible.
Pressure-only labels do not capture every force row. A force contemporaneous
with outward motion does not by itself prove that a commanded belt speed
initiated the departure; forces also respond to body motion and terrain.

Register sources/definitions/windows and input hashes before numerical array
reads. No new physical intervention, slope-only causal attribution, belt-only
causal percentage, parameter tuning or baseline change is included. Preserve
the exact recording-time convention: each state precedes the newly emitted
command; forces in a subsequent hold belong to its preceding held input.

Local evidence root: `results/straight_sideways_command_20261129/`.
Compact reports/source and conclusions follow after the audit closes.

## Completed findings

The net desired body velocity has effectively zero cross-path component
(maximum7×10⁻¹⁸m/s). This does **not** mean the individual drives avoid sideways
commands. At20.585s, native shaft/shell-B rolling targets imply equal/opposite
compatible root cross velocities of **+0.874579/−0.874579m/s** at the inferred
shell contact. Their intended sum is zero. The references are
+26.0559/−91.8959rad/s, while measured rates are only+2.1117/−2.5227rad/s.
The newly emitted shaft/shell-B commands are+1.5/−0.6Nm, both at their bounds;
they act after that recorded state.
A cancellation in desired rates therefore does not guarantee cancellation of
the actual motion. Positive cross means left of the original113° straight
tangent; the later departure is negative cross.

This early reference-cluster interval includes the complete20.585s input hold.
Its admitted nonzero contact force is on shellB, with no nonzero belt force.
That supports an early shell/shaft-reference mechanism, while leaving the
subsequent transfer to be considered separately.

**The belt cannot be exonerated in the later motion.** During control holds
[20.590,21.000), native beltB has134 nonzero-force records overlapping a
nonzero preceding held belt speed. At those physical contact points, the
belt material speed corresponds to a compatible root cross component as
negative as **−0.589507m/s**, the same side as departure. The admitted beltB
sampled cross-force integral is **−0.997301Ns**, retaining positive+0.213223
and negative−1.210525 parts; shellB's net is+0.735146Ns. Within the belt result,
the normal-force vector contributes−0.364262Ns and tangential vector
−0.633039Ns. It would be incorrect to attribute every component to the motor.

The raw transfer records also contain **25 zero-normal, nonzero-tangential
belt rows**, with net cross-force integral−0.198935Ns. These rows are retained
explicitly; pressure-only contact labels would miss them. All admitted and
rejected rows are separately available in the report. A zero-normal row is a
simulator force-reporting observation, not independently validated hardware
contact evidence.

At exactly20.800s, the captured last1ms solve has shellB force and zero force
on every belt row. Current measured cross speed is−17.339mm/s; a no-slip
kinematic decomposition gives joint motion+3.043mm/s and platform rotation
−20.410mm/s, close to that measured translation. Thus the supplied frame can
show shell-supported motion while the belt is commanded to spin. This one
solve does not exclude belt action in preceding solves or elsewhere in the
transfer window, where outward belt forces are directly recorded.

The R branch still shows later outward belt commands/forces. Its transfer
net belt integral is−1.701086Ns, with opposing shellB+1.489384Ns, despite a
smaller subsequent departure. This illustrates why individual force integrals
cannot be used as percentages of the final position error. Changing an earlier
reference changes future body motion, contacts, commands and forces together.

The conclusion is narrower than “only terrain” or “only belt”: the early
allocation requests large opposing shaft/shell motion; later belt commands
and physical belt forces can act toward the departure side. The record does
not isolate how much each actuator, slope, balance correction or slip causes
the final deviation. Motor torques are never treated as XY velocities.
Contact forces are world-frame forces **on the wheel**, sampled after each
1ms solve; their rectangular force×dt sums are not exact solver impulse
records. Root-origin velocity is also not whole-robot COM momentum.

## Evidence and checks

- [Signed command/force figure](evidence/completed_stage01/sideways_audit.png)
  and [PDF](evidence/completed_stage01/sideways_audit.pdf).
- [Numeric report](evidence/completed_stage01/report.json),
  [N control CSV](evidence/completed_stage01/N_control.csv),
  [N force CSV](evidence/completed_stage01/N_force.csv), and equivalent R CSVs.
- [Final registration](evidence/registered_stage02/registration.json) and
  [curation receipt](curation_receipt.json).

All79 I95 native fields reproduce I91 exactly for the full45s. Stateless
locator loads and native rolling references reconstruct with exactly zero
discrepancy in both arms; LQR command decomposition closes within
1.8×10⁻¹⁵. The raw mirror model supplies only kinematics via
`mj_kinematics`, `mj_comPos` and `mj_jac`; all dynamics/forward calls are
forbidden in this audit. No controller/observer/preview state is rerun.
Three focused synthetic arithmetic checks pass, not the repository suite.
The first strict floating-equality fixture failure is preserved: expected−2
and computed−1.9999999999999998; a1e−14 tolerance fixes the assertion without
changing the sign calculation. Both source registrations precede raw numeric
array reduction; stage01 and its initial test source are preserved.

Reproduce without new physics after restoring archived source paths:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/straight_sideways_command_20261129/audit.py
```

The script's fixed `completed_stage01` output must be renamed in a separately
registered source copy for any reproduction; it never overwrites a closed
stage. Original NPZs/models are bound by input hashes and remain in the I95/I91
local evidence/archives. Dense per-record reconstructed JSON rows remain local.

An [existing I-92 selected20.685s example](../../2026-11-28/video-event-audit/evidence/straight/supplement_report.json)
further separates motive from task effect: beltB's new0.308202m/s request is
0.288062m/s LQR output plus0.020140m/s rolling feedforward, with zero sync/fade
contribution at that row. Attitude and body-angular-rate feedback dominate
its LQR component. The command may serve balance while also acting toward
the departure side. This is an earlier registered example reused for context,
not an additional I-98 snapshot or new physical intervention.

At the user's fixed20.8s native frame, every raw belt force vector is zero,
while shellB carries18.127N force magnitude. Measured cross speed is
−17.339mm/s. At the inferred shell point, actual joint motion contributes
+3.043mm/s compatible root motion and base/platform rotation−20.410mm/s;
the sum−17.367mm/s closely matches observation. That instant is shell-supported
rolling with body rotation, not a directly loaded belt drive. This does not
exclude earlier/later belt forces or their effects on the present state.
Likewise, at20.585s actual cross motion is+23.773mm/s toward the path from
−11.635mm cross error: the large opposing reference pair is not itself a
net instantaneous outward velocity request.
