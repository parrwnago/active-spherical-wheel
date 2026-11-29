# I-97 — escape command strength versus actuator capacity

**Status: proposed diagnostic after an existing-record review. No new physical
trial, controller implementation, parameter selection or accepted fix.**

The user suggests that low speed or insufficient torque prevents the robot
crossing the equatorial gap on this terrain. Both remain useful hypotheses,
but insufficient requested effort and insufficient actuator capacity differ.

At the original eight +0.9 stall snapshot, 35.4 s, desired body speed is
21.48 mm/s and actual speed is effectively zero. Applied shaft/shell torques
are [0.03128, 0.05824, 0.21914] N m against [1.5, 0.6, 0.6] N m limits.
Native has no clipping throughout the 45 s prefix. Both rims carry load and
both belt commands are zero. Raising the caps alone does not alter this
same-state, unsaturated command with the original gain design held fixed.
It does not establish whether stronger useful drive, approach momentum,
posture transfer, or a combination is required to escape.

Existing I-94/I-95 interventions escape sooner with unchanged limits but fail
later recovery checks. This rules out treating a higher capacity as already
shown necessary; it does not establish a robust escape command. A two-rim
stance also constrains motion: the frozen-pose rolling reference, with zero
body angular-rate reference, predicts one contact lifting and the other
penetrating. This approximation is not proof of a permanent mechanical jam.

## Proposed discriminator, not yet run

Compare native with a short, smoothly introduced, bounded additional
joint-rate tracking torque during an observable two-rim travel stall. Keep the
posture target, observer, estimator hold, gains, path and actuator caps native.
Choose direction, amplitude, ramp, duration, abort/release rules and paired
tracking/balance/recovery criteria before launching. Record torque requests
and actual applied inputs, joint rates, body motion, both rim loads and contact
velocities. Determine whether unused authority produces useful travel, mainly
body rotation, slip, or unloading of one rim. Do not simultaneously increase
approach speed or torque caps; these require separate comparisons.

This is a proposed causal probe, not permission gating or a stability claim.
No new simulation or controller source change is included in this record.

## Straight-path clarification retained alongside the gap question

The user also suspects slope and belt motion in the I-95 straight -1.0 rad
departure (151.014 to 68.622 mm under reference correction). Existing records
show the amplified reference cluster at 20.430–20.585 s, followed by the first
recorded belt-B pressure in this transfer at about 20.615 s. Later belt loading
and nonzero preceding belt commands overlap. Thus an upstream reference
contribution does not exonerate subsequent belt traction or terrain. A
shell-only video frame cannot describe every intervening contact solve.

These times are 5 ms last-solve pressure samples, not the complete contact-force
history. The recorded pressure intervals do not quantify a belt/gravity causal
share. A force/terrain chronology and, if justified, a separate matched belt
intervention would be needed before calling the belt a harmful drive command
or the slope the sole cause. No such new test is claimed here.

Existing evidence:
[I-92 gap/straight audit](../../2026-11-28/video-event-audit/README.md),
[straight pressure/command chronology](../../2026-11-28/video-event-audit/evidence/straight/supplement_report.json),
[I-94 hold-rule probe](../../2026-11-28/gap-hold-probe/README.md),
[I-95 completed trials](../../2026-11-28/gap-recovery-and-reference/COMPLETED.md).
