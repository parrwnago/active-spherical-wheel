# I-93 — proposed belt-load measurement for contact verification

**Status: proposed design only. No estimator/controller implementation, replay,
simulation, sensor model or hardware validation has been performed.**

The user suggests a force sensor beneath each belt module to verify whether
that belt actually carries load, with the aim of preventing departure rather
than relying only on eventual recovery. This is a useful additional measurement
to investigate. Its benefit for these trajectories remains untested.

## Intended use in the existing controller

Keep the selected native LQR, momentum observer, rolling/holding feedforward and
120 ms geometric incoming-drive preview. Per-belt sensing would add evidence to
the contact estimate; it would not convert the motor interface to force control.

The current contact records influence rolling references, gain load shares,
holding feedforward and incoming preparation. A measurement should constrain
those shared records consistently, rather than just zeroing a final belt
command or changing one diagnostic field. Retain the observer for net wrench
and the geometry model for contact position, normal and remaining shell support.
A positive belt load does not establish exclusive support, precise contact
location, no slip or a correct drive command. Do not force a one-hot contact
state when multiple surfaces can be loaded.

Proposed behavior:

1. When a reliable measurement indicates little belt load, avoid assigning
   substantial body-support authority to that belt. Still allow bounded
   unloaded-drive preparation toward matching touchdown surface velocity.
2. As measured belt load rises, transfer the relevant feedback/feedforward and
   preparation weights consistently. Preserve bounds on total commands and
   avoid jumps in reference rates and mode-dependent commands.
3. Use distinct contact-on/contact-off thresholds and a documented low-latency
   filter/confidence rule. Treat stale, saturated or ambiguous measurements as
   uncertain, rather than an unquestionable binary oracle. Thresholds and delays
   are not selected or tuned in this proposal.

Force-based contact classification with hysteresis is established practice in
other robots; [Pronto, section 4.2.1.1](https://pmc.ncbi.nlm.nih.gov/articles/PMC7805780/)
describes a Schmitt-trigger contact classifier. This supports the general design
choice, not transfer of its robot-specific thresholds or evidence of benefit on
this spherical-wheel robot. Existing load-weighted gain interpolation alone
does not guarantee smooth commands or closed-loop stability.

## Mechanical and simulation boundary

The sensor must intercept the load path of **each belt module separately**.
A sensor beneath the common carrier could also see shell-transmitted loads.
Alternative mounts bypassing the sensor would invalidate direct load inference;
the [ATI transducer mounting manual, section 3.2](https://www.ati-ia.com/ja-JP/app_content/documents/9620-05-Transducer%20Section.pdf)
discusses the importance of the intended sensing interface. This is a mounting
principle, not a sensor purchase recommendation.

Module gravity, inertia, motor reactions and any preload crossing the sensing
interface must be accounted for. Because the module rotates and terrain load
directions vary, a single-axis cell needs an observability check; the appropriate
axis count is not decided here. A module reaction wrench is not automatically
the ground normal force or the sum of contact pressure magnitudes.

Currently the belts are geometries on the shared carrier, not independently
instrumented links. A realizable virtual sensor would require a separately
defined measurement/load path, with preserved mass/inertia and a documented
noise, bias, bandwidth, sampling and delay model. None has been added.

## What it could address, and what it would leave open

[I-92](../video-event-audit/README.md) observes wrong inferred belt/shell families
during late-eight switching. Better load information could reduce that error
and subsequent amplification. However, body-up tracking already deteriorates
on shell support before renewed belt contact. It is not established that a belt
sensor prevents the initial departure.

The straight −1 reference burst occurs with correct contact assignment. Its
unreasonable rolling references need separate controller/reference treatment;
adding a load measurement does not solve that mathematical feasibility problem.
Several previous bounded/damped candidates had mixed or rejected outcomes, so
this proposal does not reclassify those methods as demonstrated cures.

The eight +0.9 gap pause has good estimated two-rim loads, no belt loading and
nonzero unsaturated torques. Belt sensing alone does not resolve simultaneous
rim compatibility or explain why those torques failed to produce translation.

## Small proposed diagnostic, before a larger implementation

First audit a sensor-assisted contact-routing proposal on saved states using
**only the two belt loads** as extra information. Keep other contact quantities
inferred. Label summed simulator belt pressure as an ideal diagnostic oracle,
not the output of a modeled real load cell. Check whether routing and command
handover would actually change. Saved-state replay cannot establish a new robot
trajectory after commands change.

If that audit shows meaningful action, compare baseline versus the precisely
defined ideal-belt-load routing policy in matched live simulations on the same
phases/routes, before evaluating a realizable noisy/delayed sensor. Keep gains,
limits, reference and all other methods fixed. Specify measurement timing and
what is supplied before running; do not also supply exact contact points,
normals, shell loads or future terrain. Keep preparation active and verify all
consumers use consistent corrected records.

Register the protocol and source before any new run. Retain I-91's trajectory,
balance, arrival and full angular-settling screens, and measure peak departure,
recovery dwell, contact-mode disagreements, command jumps and saturation.
Improved final position alone is insufficient. If this defined ideal-input
policy fails to improve motion, do not assume that buying a sensor or tuning
its thresholds will fix the same policy. That would not prove every possible
use of a load measurement is useless.

**Baseline/source:** I-91 B060 Gazebo/DART, original native controller and gain
design, 0.60 m/s operating belt cap; current repository `8249bb5` after I-92.
The existing nine physical completions and one-of-nine full acceptance result
remain unchanged. No new result or default promotion is claimed.

Source inspection: [contact/rolling path](../../../../src/spherical_wheel/offroad_control.py#L548),
[load-weighted feedback](../../../../src/spherical_wheel/offroad_control.py#L768),
[incoming preparation](../../../../src/spherical_wheel/synchronization.py#L180),
[merged belt geometry](../../../../src/spherical_wheel/model.py#L303).
Line numbers describe this inspected revision, not a historical sensor implementation.
