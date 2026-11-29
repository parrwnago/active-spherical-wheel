# I-97 — escape command strength versus actuator capacity

**Status: completed and analyzed; insufficient benefit, baseline retained.**

The extra torque was delivered, but the stall only shortened **10.285 to
10.205 s**. Both benefit checks fail; all nine other paired checks pass.
The gap remains unresolved. This rejects the fixed conservative pulse, not
every stronger/longer drive strategy or faster approach speed. The original
proposal and chosen initial settings are retained below.

## Completed result

Two Gazebo Classic/DART runs reach45s/9001states each with observedexit0 and no
reported physical failure. Fresh N reproduces all79 original I-91 prefix fields
exactly, with only the declared shortened terminal-held mask. Source/inputs
remain fixed. There are two process attempts and two completed recordings;
no retry or broader campaign.

| Measure | Native N | Extra drive E |
| --- | ---: | ---: |
| 25–40s longest sampled stall | 10.285 s | **10.205 s** |
| 25–40s timed-error peak | 227.313 mm | **226.191 mm** |
| Whole45s path departure peak | 95.380 mm | 93.117 mm |
| Whole45s absolute tilt peak | 8.377° | 8.377° |
| Whole45s50ms root acceleration peak | 2.214 m/s² | 2.143 m/s² |
| Whole45s total angular-speed peak | 0.581 rad/s | 0.581 rad/s |
| Clipped-command exposure | 0 s | 0 s |
| 45s timed-target error | 6.759 mm | 6.806 mm |

The two benefit limits remain<=5s stall and<=159.119mm local timedpeak. They
fail. The formal common stop label is `STOP_FEATURE_INITIAL_REGRESSION`; here
it denotes insufficient benefit, **not a failed paired safety condition**.
This45s prefix cannot establish full133s arrival or rotation settling.

E applies399nonzero extra-command rows from28.345–30.335s; first physical-state
difference is28.350s. Trigger28.340, timeout return29.840, done30.340s. Peak
extras are[0.119057,0.012782,0.011691]N m. No headroom projection, slew override
or tracking-opposed extra row occurs. The pulse was delivered as designed;
it was not suppressed by the actuator caps.

### Why the extra command had little effect

A separately registered **posthoc**29/30s check finds native feedback strongly
countering the helper. At29s the extra shaft torque is+0.11837N m, while the
E-branch native command differs from N by−0.12506N m. The net applied difference
is only−0.00669N m. The shaft attitude-feedback term alone differs by−0.12244N m.
At30s extra+0.09637 is met by native difference−0.10479N m, net−0.00841N m.
Extra translation is negligible while the two-rim stance remains.

These are dependent closed-loop term differences, not independent force-cause
percentages. They show the unchanged balance target largely counteracting this
additive torque attempt. They do not prove that larger motors, a bigger pulse,
or approach momentum would solve the gap. Coordinating propulsion and intended
support transfer with balance remains different from adding torque on top.

Independent evaluation agrees on460scalar and31boolean comparisons and all11
gate decisions, maximum numerical discrepancy2.22×10⁻¹⁶. Each capture contains
15000one-millisecond solves/3000completeholds/0failedholds. Final focused
scopes:20feature,6runner,4primary arithmetic and2independent closure contracts;
earlier overlapping stages are not additional tests or the repository suite.

Evidence: [combined findings PDF](evidence/analysis/findings_stage03/I97-I98-findings.pdf),
[gap and follow-up plot](evidence/evaluation/completed_stage01/gap_and_followup.png),
[full0–45s video at2×](../../../../results/gap_drive_strength_20261129/publication/completed_stage01/effort_native_vs_E_full45s_2x.mp4).
Media source was registered after N launch, before new outcome reads and E
launch; the full45s selection was declared earlier. Exact timestamps are
preserved; concrete media code is not called pre-N-physics code.

The first two reading-copy PDF stages remain preserved. Final stage03 adds the
registered posthoc feedback-counteraction explanation without changing metrics
or criteria. Result-owned feature/runner source and rejected evidence are
archived; production defaults and selected baseline remain unchanged.

## Original question and proposed diagnostic, retained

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

## Approved initial design, before new physics

Use the original I-91 Gazebo Classic/DART eight +0.9 rad, yaw158°, physical
45 s prefix of the unchanged133 s route. Keep native LQR, momentum observer,
inferred support, holding/rolling feedforward and120 ms geometric preparation;
exact simulated body state is allowed, solver contacts are evaluation-only.
Original gain design and torque bounds[1.5,.6,.6]N m stay fixed; experimental
belt operating caps remain .60m/s. Control/physics remain5/1ms.

Trigger persistent two-rim travel stall using the same observable conditions
as I-95 G: demand>.01m/s, actual<.003m/s, each shell>=8% load, belts<=2%,
adequate total load, near-gap geometry, significant requested across-gap
component and .25s dwell. Keep the native estimator hold. One attempt per reset.

The extra three-joint torque target is
`d[j] = 0.10 * bound[j] * tanh((reference_rate[j] - measured_rate[j]) / 0.20)`.
Maximum extra budgets are[.15,.06,.06]N m. Use .5s smooth rise, at most1s
full-target activity and .5s return. Bound the requested extra's per-joint slew
to `1.875 * budget / .5s`. Contact release, recovered motion, stop/reversal,
unsafe tilt/rate or native saturation request return. Native pre-sync command
headroom has priority; an already infeasible native base receives no extra.
Any headroom override of smoothness is explicitly logged. The extra can lag
the instantaneous rate-error direction; no passivity, total-command slew or
closed-loop stability guarantee is claimed.

Add the torque before the existing synchronization/fade/clipping stages.
Do not modify native gains, references, nominal integration, observer,
posture target or support weights. Guard the unchanged native calculation and
record the added contribution separately. A negative result concerns this
declared amplitude/duration, not every possible stronger-drive strategy.

Require fresh native all79 saved-field equality, with the declared shortened
terminal-held exception. Freeze source/inputs/settings/evaluation before the
native/E pair. Capture27.5–42.5s1ms solves. Keep I-95 G benefit/safety criteria
unchanged for comparison and report full45s follow-up, including later jerks.
This prefix cannot establish full133s arrival/rotation settling. Any broader
campaign requires benefit and nonregression first; no default adoption.
