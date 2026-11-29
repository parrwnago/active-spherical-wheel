# I-107 follow-up: early synchronization versus loaded-belt feedback

29 November 2026. Source/saved-report clarification only. No new physical
episode, numeric acceptance gate, controller change or implemented candidate.
Same I107 native straight−1rad/yaw113deg Gazebo Harmonic/DART baseline,5ms
control/1ms physics and1.5/.6/.6N m,.6/.6m/s operating caps.

## Why small shell radius does not explain the large belt command

For one shell rotation with other motion held fixed, its tangential speed
contribution has magnitude `effective_radius * shell_angular_speed`. A smaller
radius gives a smaller contribution at fixed angular speed; maintaining the
same tangential contribution requires a larger angular speed. Complete contact
kinematics also include platform translation/rotation and common-shaft motion.
An angular rate in rad/s cannot be copied numerically into a belt speed in m/s.

The0.560488m/s command at20.925s is mostly a new balance correction, rather
than a speed obtained by converting current shell rotation:0.546193m/s LQR
plus0.014295m/s rolling feedforward. The LQR includes0.296270 attitude and
0.160091 angular-rate contributions. Native belt feedback is zero on the
shell-supported branch and active on the belt-supported branch. The output
does not enforce continuity between the two objectives. This arithmetic
identifies the command source, not a proof that the full correction is needed
or that changing it will improve the complete trajectory.

## The5ms interval was not the preview lead time

Five milliseconds is the controller's update/hold interval. The native
geometric preview already looks up to120ms ahead on the estimated local plane.
Saved I107 native records show preparation active at20.000s(B.017510m/s,
blend.35256),20.100s(.024920,blend.71483) and20.400s(.015847,blend.99307).
These are repeated, recomputed local previews, not one reliable prediction
made600ms before an eventual transition. First raw belt-B force in the audited
window occurs20.606s. The0→.560488 jump at20.925s is a later support switch,
not the first time the belt is commanded or first belt arrival.

At20.600s preparation supplies.002091m/s with blend1; at20.605s inferred belt
loading turns preparation off and activates.255615m/s total feedback/FF.
This directly illustrates the mismatch between the preparation and takeover
objectives. More lead time alone does not guarantee a smooth loaded response.

## What the existing matching actually does

[Synchronization source](../../../../../src/spherical_wheel/synchronization.py)
integrates measured generalized velocity at constant speed into a private
kinematic state. At the candidate incoming belt point it computes

`belt_target = -(axis · point_velocity_without_belt) / (axis · axis + 1e-8)`

where both the axis and point velocity are projected onto the estimated ground
tangent plane. This cancels motion along the incoming belt's available axis;
one scalar belt speed cannot generally cancel every tangential direction.
It includes measured body/common-shaft motion and future geometry. The outgoing
load-weighted contact velocity is calculated for diagnostics, but is not the
belt target in this implementation. Under ideal stationary-ground no-slip,
zero incoming ground-relative contact velocity is the consistent target.
Matching a sliding outgoing contact's nonzero slip is a different objective.

Preparation weight requires approaching geometry and predicted gap<=20mm;
it falls to zero by5%of inferred total support load. It is neither always-on
pre-spin nor a persistent handoff mode. The loaded LQR then contributes its own
correction. Source functions: `ContactSynchronizer.preview`,
`OffroadController.command`, `OffroadController._terrain_feedback`.

## User proposal and next design question

Preparing the incoming belt earlier and keeping compatible tangential speed
through support transfer is a reasonable objective. Use measured motion and
contact geometry rather than copying a desired or raw shell angular speed.
The unresolved part is continuous transfer from this matching speed to the
balance correction while support estimates alternate. A possible policy would
keep a coherent matching target and introduce loaded feedback continuously,
with bounded total-command change and retained balance authority. These are
design hypotheses, not an implemented fix or stability claim. The earlier
total-belt causal comparison remains useful before selecting a new policy.

Evidence: parent compact report/registered source ZIP, existing I107
`completed_stage02/N_control_rows.json` and `detail_stage01/report.json`.
No old closed archive, reading PDF or result has been rewritten.
