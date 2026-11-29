# Proposed next gap diagnostic — not implemented or run

I-95 G reduced the two-rim stall, but failed its registered tilt, follow-up timed
error, acceleration, angular-speed and clipping gates. Those decisions stand.
The new audits below were performed **after** those outcomes. They do not alter
the sealed I-95 campaign, its parameters, acceptance rules or tracked snapshots.

## What the additional saved-data audit distinguishes

`control_consumer_stage01/registered_before_arrays.json` binds the source,
precision history and feature rows before its new numerical reductions.
Its fixed 40.8–42.3 s window contains 213 desired-up rate samples above the
existing TiltReference design rate of 60°/s. All 213 are outside the equatorial
rim filter mode and have the axial hold disabled. There are no rim-mode
transitions in that window; the maximum scheduled-gain step is only 0.03623 in
Frobenius norm. Raw native target rate peaks at 174.011°/s and filtered estimated
normal rate at 178.892°/s. The later event is therefore different from the
late-eight opposite-sign gain-branch example and from R's shell/belt chatter.

The only equatorial-rim mode exit in 27.5–45 s is at 31.675 s. The release window
30.8–31.5 s peaks at 23.527°/s native target motion, and the 38.0–38.6 s tilt-peak
window at 31.360°/s; neither has a >60°/s target sample. These are separate
events, not one continuous fast transition.

The reference and holding-feedforward consumers move together. At 41.045 s,
the support-command step is [-0.015720, 0, +0.021814] N m across shaft/shell A/
shell B, and the LQR step [+0.005253, -0.032440, -0.041617] N m. These dependent
closed-loop terms are not independent causal effect percentages. The command
emitted at a row acts after that recorded state.

`geometry_extension_stage01/registered_before_arrays.json` registers a separate
check of the native rim classifier, `R*abs(carrier_axis dot estimated_normal)`.
Its band is 12 mm. At exit, the value is 12.230 mm. In the later 40.8–42.3 s
window it ranges from **73.479 to 99.819 mm**, including 95.017 mm at 41.045 s.
A small geometry hysteresis cannot cover this event. Extending a rim label that
far would misrepresent the geometry. The classifier is based on the estimate;
it is not independent terrain-normal truth.

At the 38.285 s tilt peak, the added G offset is 0.000407° and the branch's own
native target already requests 11.052°. A rate conditioner cannot promise to
remove that sustained tilt while converging to the same target. I-95's stricter
paired tilt failure must not be erased by substituting another future limit.

## Why another generic tilt filter is not the next supported conclusion

I-43 already tested global total-angle shaping with the existing two-stage
TiltReference generator, tau 0.08 s and maximum rate 60°/s, both with and without
a consistent body angular-velocity reference. It improved early demand but
failed broader raw-reference/turn criteria. I-87/I-88 later isolated angular
rate/reference slew and retained important regressions. A post-gap filter with
different scalar settings is a new scoped trial of that same family, not a
newly established mechanism or a solution inferred from the current videos.

The current intrinsic normal is inferred from force/moment and equivalent
contact geometry. It is not a terrain-map normal. Correct support family and
point can coexist with rapid intrinsic-normal movement. The estimator uses a
0.2 s rim filter and 0.02 s ordinary filter; holding the axial component has a
specific two-rim interpretation. The present audit does not show whether the
later normal movement is genuine contact motion, geometry-induced variation,
observer dynamics, response to actuation, or a combination. It does not resolve
"controller versus estimator" causation.

## One narrow mechanism to consider before another large campaign

A separately registered **balance-control-normal** diagnostic is more
discriminating than globally retuning angle/rate shaping. Preserve the native
momentum observer, locator and estimator outputs. Arm only after the observable
gap-recovery release event. A possible trigger is fast total desired-up motion
during loaded single-support operation, using the inherited 60°/s design rate
as an engineering trigger rather than fitting a new threshold to success.

For this diagnostic, a separate causal low-pass of the current normal could
reuse the existing 0.2 s time constant as an explicit **control bandwidth**,
without calling the later geometry a rim. Initialize from the previously used
control normal to avoid an entry jump. The same conditioned normal would feed
only (1) the native normal-to-attitude rule before adding G's bounded offset and
(2) native static support-torque construction with current axes and inferred
load weights. Keep measured body-rate damping, all gains, requested path,
rolling allocation, original contact estimate and final clipping unchanged.
Do not simultaneously add a new angular-rate reference.

The raw normal must remain available to the locator/estimator, geometric contact
records, vertical kinematic bookkeeping and native preview plane. This makes
the first probe's two altered consumers explicit. It is not a claim that every
normal consumer has been made coherent, and it does not test improved contact
prediction. Raw observer normal, conditioned control normal, original native
target, actually used total target and both support-torque versions must be
logged separately. Trigger/release rules, conditioning integration, exact
consumer guards and descriptive or acceptance criteria must be finalized and
frozen before any physical trial; no such implementation or physical trial is
included in this note.

This conditioning deliberately lags the currently inferred physical contact
lever and therefore can undercompensate a real slope change or worsen balance.
It also changes future state/contact history. A measured benefit would establish
a contribution of this two-consumer branch in the tested case, not prove that
the raw contact estimate was wrong. A null result would not exonerate preview,
other configurations or the full controller. Absolute tilt, raw-native up
error, trajectory recovery, acceleration, full angular speed and clipping must
remain visible; a lower error to a moved target is not sufficient evidence.

The immediate action remains interpretation of the separately frozen I-96
gain-branch probe. No additional physics, new policy module or parameter search
was performed for this gap design audit.
