# Controller and contact-estimation iteration log

This records the research process: what we expected, what we tried, what the
evidence showed, and why the next experiment changed. Unsuccessful candidates
remain part of the record.

First backfill compiled **2026-11-25, America/New_York**, from the conversation,
source review, and saved artifact families `20261124` and `20261125`. The IDs
describe the research sequence; they do not assert exact local start times.
The two-contact fixtures were developed alongside the diagnostic study.

- [Presentation notes and selected clips](docs/iterations/2026-11-25/README.md)
- [Evidence manifest, source paths, sizes, and hashes](docs/iterations/2026-11-25/evidence_manifest.json)
- [All 30 focused trial rows, with campaign and iteration IDs](docs/iterations/2026-11-25/all_trial_metrics.csv)
- [Controller details and reproduction options](OFFROAD.md#estimated-contact-correction-diagnostics)

## Research question and starting point

Can the spherical wheel balance and follow trajectories using contact estimates
and inputs that could eventually be available on a real robot?

The existing controller is **gain-scheduled LQR with contact-aware feedforward**.
This work did not introduce LQR. There is no physical robot yet. Simulated body
pose/velocity and joint measurements are exact, and the belt drives are ideal.
The simulation does not provide electrical motor-current measurements.

The controller mode matters:

| Mode | Contact information available to control |
| --- | --- |
| `terrain_aware` | Solver wrench, contact locations, and load shares. This remains the global `OffroadParams.mode` default. |
| `momentum_observer` | Estimated net wrench, but solver contacts still inform rolling feedforward, gain blending, and synchronization. |
| `hardware` | Estimated wrench, contact records, and load shares through a contact-free `StateMirror`. Explicitly selected for our estimated-contact studies. The name does not imply hardware validation. |

The rolling allocation default remains `least_squares`. Every damping/bounded
candidate below is an opt-in experiment.

## Iteration overview

| ID | Question or change | Observation | Decision |
| --- | --- | --- | --- |
| I-01 | Audit measurement sources and run the existing modes | An observer wrench alone did not remove all solver-contact dependencies; estimated-contact mode could be tested separately. Initial MuJoCo evidence was distinguished from Gazebo evidence. | Establish the correct controller/data baseline. |
| I-02 | Add more Mars trajectories and starting phases | 19/21 runs completed, but only 2/21 passed every quality gate. | Investigate corrections rather than equating completion with good tracking. |
| I-03 | Log command components and velocity consistency | A modest requested body velocity could produce extreme opposing speed references near aligned drive directions. | Isolate allocation demand and estimator/transition behavior. |
| I-04 | Test controlled two-contact geometry | Two rims were represented well; a V-groove exposed the ambiguity of one equivalent support point. | Document the estimator's multi-contact limitation. |
| I-05 | Add uniform damping, coefficient 0.01 | Reference spikes decreased, but some tracking and attitude results worsened. | Retain the original allocation default. |
| I-06 | Bound references; add speed/change costs, both 0.001 | Bounds held, but the difficult +0.90 figure-eight regressed. | Test whether a higher speed cost avoids excessive demand. |
| I-07 | Increase the speed cost to 0.005 | +0.90 improved substantially; triangle tracking worsened. | Do not apply the stronger cost globally by default. |
| I-08 | Adapt speed cost from 0.001 to 0.005 using geometry | Triangle tracking recovered, but the -1.00 figure-eight regressed. | Preserve this unsuccessful candidate and investigate its correction event. |
| I-09 | Decompose the remaining large correction | Support identity switched rapidly while attitude/velocity feedback dominated belt demand; allocation residual was tiny at the inspected onset. | Inspect support transitions and gain blending next. |
| I-10 | Next experiments | Proposed, not executed. | Test one transition-continuity change against the retained baseline. |
| I-11 | Review the user's tilt/configuration hypothesis | Same platform attitude permits strong or singular geometry; earlier weak geometry preceded lean-error growth in the adaptive regression. Offline review only. | Map configuration, requested direction, and reference-relative balance error before choosing the next weight policy. |
| I-12 | Execute the configuration/direction map | 17,739 kinematic configurations, 141,912 direction cases, and 6,560 boundary samples show direction-dependent feasibility and finite shell/belt boundary jumps. | Prefer configuration-and-direction evidence to a tilt-only schedule. |
| I-13 | Check whether the smooth coefficient produces smooth behavior | Saved contact-map and feedback changes remain abrupt; several switches are actual physical contact changes. | A smooth scalar formula alone does not make the whole controller continuous. |
| I-14 | Run short controlled Gazebo comparisons | 40/40 completed; difficult-direction tracking remains poor with the existing adaptive allocator. Initialization also confounds the nominal pitch perturbation. | Retain the limitation and all cases; do not claim a new successful weight law. |
| I-15 | Next targeted continuity experiment | Proposed, not implemented. | Test one smooth shell/belt feedback-transfer rule while keeping the contact estimator and allocator fixed; particle filtering remains deferred. |
| I-16 | User correction: the original singularity involves shaft and hemisphere drives at one contact | I-15 focused on a separate handover issue. Fixed-hemisphere evidence already demonstrates the geometric loss of a travel direction. | Prioritize configuration/direction-aware allocation and consistent motion references at fixed hemisphere contact; test handovers separately afterward. |

## I-01 — Audit the controller and establish simulation evidence

**Question.** Does using a momentum observer mean the controller no longer uses
simulator-only contact information?

**Work.** Reviewed the existing data paths, distinguished the three modes above,
and ran existing controller tests. The first four ramp/hills runs were MuJoCo
runs, not Mars-yard Gazebo runs. That scope distinction was corrected explicitly.
They completed, and the associated selected test run passed 19 checks.

The subsequent Gazebo setup checks passed 9 tests. Four circle/crater runs
compared `terrain_aware` and `momentum_observer`: both circle runs completed, but
the observer crater run fell at 25.35 s while the force-aware run completed
55.5 s. These modes still used solver contact records for rolling feedforward.

Two separate Gazebo demonstrations explicitly selected `hardware`. Both completed:
circle peak/final error 128.9/2.1 mm; crater climb 674.5/31.3 mm. Contact-truth API
guards checked 19,102 controller updates. The crater's large peak error remained
visible despite completion.

**Learning and decision.** Keep simulator/measurement provenance explicit. Use
the estimated-contact mode for the next experiments; do not describe it as a
tested real-robot sensor pipeline. Physical encoder/body-motion capture is
future work because there is no robot.

**Evidence:** [initial MuJoCo report](docs/iterations/2026-11-25/initial_mujoco_summary.json),
[Gazebo observer crater failure](docs/iterations/2026-11-25/initial_gazebo/crater_rim_climb_momentum_observer.json),
[Gazebo force-aware crater run](docs/iterations/2026-11-25/initial_gazebo/crater_rim_climb_terrain_aware.json),
[estimated-contact demonstration report](docs/iterations/2026-11-25/feedforward_summary.json).

## I-02 — Broaden the trajectory baseline

**Hypothesis.** More trajectory shapes and starting phases will reveal where
corrections occur and how much the outcome depends on contact transitions.

**Experiment.** Existing Gazebo/DART Mars trajectories, explicitly using
`hardware`: all 15 routes at phase +0.30 rad, plus the figure-eight, triangle,
and out-and-back at +0.90 and -1.00 rad, for 21 runs.

**Result.** 19 completed; 2 passed all acceptance gates. The steep descent fell
at 9.785 s and the lava crossing at 11.240 s. Guards checked 260,353 controller
updates. The extra phases are different initial configurations, not repeated
identical-start trials.

**Learning and decision.** Route completion was encouraging but insufficient.
Retain attitude, settling, saturation, and trajectory-error gates. Use three
figure-eight phases and two simpler shapes as a focused correction study.

**Evidence:** [21-run report](docs/iterations/2026-11-25/trajectory_summary.json),
[trajectory figure](docs/iterations/2026-11-25/figures/trajectory_paths.png),
[original run definition](docs/iterations/2026-11-25/reproduction/trajectory_suite.py).

## I-03 — Make the corrections observable

**Hypothesis.** A correction could start with contact-estimate changes,
unachievable rolling commands, actuator clipping, or reference behavior. Logging
the separate contributions should distinguish these possibilities.

**Change.** Added optional estimated-contact/load logging, rolling references,
LQR/feedforward/support/transition components, clipping, and input alignment.
Added the proposed velocity-consistency diagnostic using measured motion,
estimated contact geometry, joint rates, and preceding applied belt speeds.
It initially only records disagreement; it does not alter commands.

**Finding.** In the D10 baseline +0.90 figure-eight at 31.650 s, desired horizontal
velocity was about 0.066 m/s, but joint references included shaft +488.6 and
shell B -1760.5 rad/s. Both available motions at the estimated loaded point were
almost aligned. The reconstructed normalized Jacobian condition number was
about 3961. Only shell B was estimated to carry load; this did not require both
hemispheres to touch the ground. Large torque requests were then clipped to
the existing actuator limits.

These were **speed references, not measured motor speeds**. Geometry reconstructed
from saved float32 data is approximate; its inverse differs slightly from the
original logged inverse in this ill-conditioned configuration.

**Engineering corrections.** Logging now distinguishes allocator reference
velocity from the slope-adjusted feedback reference and uses the preceding
requested command for preceding-interval saturation. An initial instrumentation
test run had 1 failure/12 passes due to an invalid short-path/ramp test setup;
the saved trace also reflects source edits made while the old test process was
running. Later alignment checks passed. This was not evidence that the path
constructor ignored its arguments.

**Learning and decision.** Numerical feasibility without actuator/reference
limits is not enough. A velocity mismatch is not uniquely contact-radius error:
slip, clipping, support ambiguity, and motion uncertainty can also contribute.
No particle filter or mismatch feedback was implemented here.

**Evidence:** [singularity event](docs/iterations/2026-11-25/allocation_event.json),
[velocity-consistency figure](docs/iterations/2026-11-25/figures/velocity_consistency.png),
[initial test failure](docs/iterations/2026-11-25/tests/instrumentation_initial_failure.log),
[later alignment checks](docs/iterations/2026-11-25/tests/reference_alignment.log).

## I-04 — Check the multi-contact limitation

**Question.** Can a net force/moment estimate locate more than one actual support?

**Experiment.** Two controlled Gazebo fixtures: simultaneous equatorial-rim
support, and two contacts on one shell in a V-groove whose local normals differ
by 50°. These use exact solved net wrench to isolate contact-location geometry
from observer error.

**Result.** Rim points/load shares were represented within the tested tolerances.
In the groove, the two actual normals differed by 50°, but the locator returned
one equivalent support point more than 40 mm from either actual point. The net
wrench remained consistent with that equivalent point. Both fixture tests passed
because they checked these expected properties, including the limitation.

**Learning and decision.** A good net wrench/equivalent contact is not proof of a
correct contact distribution. General multi-contact traversal was not demonstrated.
Contact particle filtering remains a proposal to evaluate after diagnostics,
not an implemented estimator or an established solution.

**Evidence:** [fixture tests](tests/test_multicontact_diagnostics.py),
[saved fixture test run](docs/iterations/2026-11-25/tests/multicontact.log).

## I-05 — Uniformly damp the allocation

**Hypothesis.** A normalized drive-speed penalty can prevent large opposing rates
when exact velocity matching requires an ill-conditioned inverse.

**Experiment.** D10 campaign: the five focused baseline cases from I-03 and five
matching runs with damping coefficient 0.01 m/s per normalized drive unit.
Normalization was 5 rad/s for joints and 0.3 m/s for belts; these were preferences,
not hardware speed limits. Original timed trajectories were retained.

**Result.** All 10 completed; none passed every gate. At +0.90, maximum joint
reference fell from 1760.5 to 4.4 rad/s. But -1.00 figure-eight moving RMS error
increased from 51.1 to 86.4 mm, with peak error increasing from 116.3 to 361.8 mm.

**Learning and decision.** Suppressing the inverse's extreme requests did not
consistently improve the coupled controller. Keep `least_squares` as the default.
The next experiment adds explicit bounds and separates speed/change costs.

**Evidence:** [D10 table](docs/iterations/2026-11-25/diagnostic_comparison.csv),
[comparison figure](docs/iterations/2026-11-25/figures/uniform_damping_comparison.png),
[slow event clip](results/contact_diagnostics_20261125/videos/figure8_phase090_event_slow.mp4).

## I-06 — Bound references and penalize reference changes

**Hypothesis.** Tracking, normalized speed demand, and reference changes can be
traded explicitly while enforcing a finite reference envelope.

**Change.** Bounded least squares with load-normalized contact weights. Speed
limits `(20,20,20,.3,.3)`; acceleration limits `(100,100,100,3,3)` per second,
with joint channels in rad/s and belt channels in m/s. These are simulation
reference assumptions. Speed and change coefficients both 0.001. The LQR gains,
holding torques, and final plant actuator limits remain in place.

**Experiment.** W20 campaign began with a fresh five-case baseline and five
bounded runs. The complete W20 campaign also includes I-07 and I-08: 20 runs
total, not 20 additional runs at each iteration.

**Result.** All five bounded runs completed and obeyed both reference bounds.
Four cases had lower moving RMS error than the fresh baseline. The +0.90 case
regressed from 50.5 to 67.6 mm RMS and 190.9 to 246.7 mm peak error. An unloaded
shell reached 44.3 rad/s despite the 20 rad/s reference cap.

**Engineering corrections during review.** Fixed stale last-loaded references
being restored after stopping/restarting during a contact dropout. Fixed the
nonhardware Gazebo path to use its external contact provider. Added regression
checks and explicit matrix validation. Per-run source hashes retain these code
differences; later variants were not merely relabelled copies of this source.

**Learning and decision.** Reference feasibility is enforced, but actual joint
speeds and final belt-command acceleration are not bounded by this allocator.
Speed demand is a proxy, not torque/current/energy cost. Test stronger demand
penalization without promoting this candidate.

**Evidence:** [initial bounded report](docs/iterations/2026-11-25/comparison_initial.json),
[comparison figure](docs/iterations/2026-11-25/figures/comparison_initial.png),
[44.3 rad/s excursion still](docs/iterations/2026-11-25/figures/bounded_initial_excursion.jpg).

## I-07 — Increase the fixed speed cost

**Hypothesis.** The 0.001 speed cost still permits excessive demands near difficult
geometry; 0.005 may make temporary tracking error preferable.

**Experiment.** Five W20 runs, speed cost 0.005 and change cost 0.001, with the
same bounds, original timed paths, starting states, and fresh baseline.

**Result.** The +0.90 figure-eight improved: peak error 190.9 → 85.3 mm, final
error 190.2 → 19.9 mm, and maximum joint reference 1760.5 → 2.1 rad/s. However,
triangle moving RMS increased 24.4 → 35.2 mm and peak error 68.8 → 166.2 mm.

**Learning and decision.** One fixed penalty did not produce the desired tradeoff
on every route. Preserve both the improvement and regression; test a geometry
dependent coefficient rather than choosing a coefficient by route name.

**Evidence:** [fixed-cost report](docs/iterations/2026-11-25/comparison_effort005.json),
[all-case figure](docs/iterations/2026-11-25/figures/comparison_effort005.png),
[+0.90 event clip](results/weighted_allocation_20261125/videos/figure8_bounded_effort005_p090_event.mp4).

## I-08 — Adapt the speed cost to estimated geometry

**Hypothesis.** Keep a low cost when control authority is good, increasing it as
the horizontal drive directions align or their levers vanish.

**Change.** Blend speed-cost coefficient from 0.001 to 0.005 using
`threshold²/(s²+threshold²)`, with threshold 0.02 and `s` the smaller singular
value of the normalized, load-averaged horizontal contact Jacobian. The blend
changes the penalty on all normalized drive rates; it is not an independent
penalty applied only to the weakest singular direction.

**Experiment.** Five W20 cases, same timed references and bounds. No reference
governor or trajectory-clock slowing was applied.

**Result.** Triangle RMS returned to 23.4 mm, versus fresh baseline 24.4 mm.
The -1.00 figure-eight regressed: RMS 41.3 → 77.1 mm, peak error 104.9 → 317.8 mm,
and final error 63.9 → 87.7 mm. Bounds still held. Maximum actual joint speed
across the adaptive cases reached 32.85 rad/s.

**Learning and decision.** The plausible geometry-based rule did not consistently
improve closed-loop behavior. Keep it opt-in, retain the original default, and
inspect the regression rather than continuing coefficient searches. Each W20
setting completed 5/5 runs and passed every acceptance gate on only 1/5.

**Evidence:** [adaptive report](docs/iterations/2026-11-25/comparison_adaptive.json),
[all-case figure](docs/iterations/2026-11-25/figures/comparison_adaptive.png),
[negative-phase regression clip](results/weighted_allocation_20261125/videos/figure8_bounded_adaptive_m100_event.mp4).

## W20 comparison on the original timed trajectories

Moving RMS error, millimetres; lower means closer tracking. These are single
runs per setting, not estimates of statistical significance.

| Case | Fresh baseline | Fixed 0.001 | Fixed 0.005 | Adaptive 0.001–0.005 |
| --- | ---: | ---: | ---: | ---: |
| Figure-eight +0.30 | 57.0 | 51.8 | 62.7 | 60.7 |
| Figure-eight +0.90 | 50.5 | 67.6 | 46.2 | 55.5 |
| Figure-eight -1.00 | 41.3 | 38.6 | 38.8 | 77.1 |
| Triangle +0.30 | 24.4 | 23.8 | 35.2 | 23.4 |
| Out-and-back +0.30 | 34.0 | 30.0 | 33.5 | 33.9 |

W20 completed 20/20 runs with 214,020 guarded controller updates and zero
reference-speed/acceleration violations in all 15 bounded runs. D10 and W20
have separate baselines: for example, -1.00 baseline RMS was 51.1 mm in D10
and 41.3 mm in W20. Small Gazebo numerical changes can alter later handovers;
do not attribute that baseline rerun difference to an algorithm improvement.

## I-09 — Trace the adaptive regression

**Question.** Was the remaining large correction simply unachievable allocation
or the position loop fighting accepted velocity error?

**Evidence.** The adaptive -1.00 case peaked at 317.8 mm at 29.975 s. At the
inspected onset, 28.975 s, allocation residual was only 5.66e-7 m/s with no
active allocation bounds. Yet estimated support was belt A while instantaneous
solver support was shell A. The estimated identity switched shell/belt 18 times
over 28.900–29.385 s, despite a small equivalent-point error at the onset.

Belt-A LQR demand was -1.659 m/s, versus feedforward -0.0478 m/s, with the applied
command clipped at -0.3 m/s. Its largest reconstructed LQR contributions were
attitude (-1.006), linear velocity (-0.391), and angular velocity (-0.219 m/s);
position contributed -0.041 m/s. The reconstruction matched saved LQR commands
within 8.0e-6.

**Interpretation.** These observations do not establish a single cause. They do
show that allocation infeasibility or position error alone does not explain this
onset. Accurate equivalent-point geometry can coexist with uncertain surface
identity near a patch boundary.

**Decision.** Inspect estimated support transitions and the associated gain
blending before promoting an allocator or adding a more complex estimator.

**Evidence:** [event decomposition](docs/iterations/2026-11-25/adaptive_event.json),
[annotated event plot](docs/iterations/2026-11-25/figures/adaptive_event.png).

**Follow-up:** I-11 inspected earlier samples. The 28.975 s sample above was
already partway through the disturbance; its small residual does not rule out
an earlier period of weak allocation geometry. Retain this event decomposition
and use the extended timing in I-11 when discussing the full sequence.

## Verification record

These saved runs overlap. **Do not add their counts or call them one full-repo
test-suite result.** Simulations, fixture tests, and selected regression tests
answer different questions.

| Saved check | Outcome | Scope/evidence |
| --- | --- | --- |
| Initial observer/controller tests | 19 passed | [log](docs/iterations/2026-11-25/tests/initial_mujoco.log) |
| Initial Gazebo tests | 9 passed | [log](docs/iterations/2026-11-25/tests/initial_gazebo.log) |
| First instrumentation run | 1 failed, 12 passed | Invalid short-path test setup; [original failure retained](docs/iterations/2026-11-25/tests/instrumentation_initial_failure.log). |
| Diagnostic regression run | 74 passed | [log](docs/iterations/2026-11-25/tests/diagnostic_regression.log) |
| Later reference alignment checks | 2 passed | [log](docs/iterations/2026-11-25/tests/reference_alignment.log) |
| Two-contact fixtures | 2 passed | [log](docs/iterations/2026-11-25/tests/multicontact.log) |
| Weighted-allocation selected regression run | 97 passed | Earlier source/test snapshot; [log](docs/iterations/2026-11-25/tests/weighted_regression.log). |
| Final allocator tests | 40 passed | [log](docs/iterations/2026-11-25/tests/weighted_final_allocator.log) |
| Final hardware/kinematics/diagnostics integration checks | 24 passed | [log](docs/iterations/2026-11-25/tests/weighted_final_integration.log) |

## I-10 — Proposed next iteration, not executed

1. Quantify shell/belt identity changes, load/gain changes, and their timing
   relative to attitude corrections across all five focused cases.
2. Make one continuity/confidence change to support transitions or gain blending.
   Retain balance authority and the original baseline for comparison.
3. Reuse the five cases and inspect event decomposition as well as trajectory,
   attitude, demand, and settling metrics. Expand the route suite after a
   candidate passes the focused comparison criteria.

Particle/contact filtering, a reference-progress governor, real sensor noise and
delay, and general closed-loop multi-contact traversal remain proposals or
unvalidated extensions. No real-robot experiments have occurred.

## I-11 — User hypothesis: schedule weights by tilt or configuration

**Status:** Existing-log analysis and two instantaneous kinematic checks completed;
the broader configuration sweep and new controller policy remain proposed.

**Observation and hypothesis.** The user noted that platform tilt in the earlier
example changed the available drive directions, and suggested tilt-dependent or
configuration-dependent allocation weights. Tilt can change support geometry;
the question is whether tilt alone is a sufficient scheduling variable.

**Controlled kinematic check.** On flat ground, hold the complete platform
attitude fixed at roll -20°, pitch 0°, with the contact on shell B. Changing only
the common-shaft phase changes the two contact-motion directions:

| Shaft phase | Angle between shaft/shell contact motions | Normalized weak authority |
| --- | ---: | ---: |
| -34.38° | 76.83° | 0.46534 m/s |
| -90° | 0° | approximately zero |

Both points lie inside shell B's valid surface band. These are admissible
instantaneous poses, not claimed balanced equilibria or new dynamic tests.
Even the complete platform attitude does not uniquely determine rolling authority.

**Saved-trace check.** In the original +0.90 baseline, estimated support changes
belt B → shell B from 31.645 to 31.650 s. Reconstructed weak authority drops from
0.29888 to 0.00015122 m/s, while absolute platform tilt changes only 7.151° →
7.171°. The reference-relative lean error slightly decreases. An absolute-tilt
threshold would not explain this abrupt estimated-geometry change.

Looking earlier in the adaptive -1.00 regression refines I-09:

| Time | Absolute tilt | Reference-relative lean error | Logged allocation residual | Logged weak authority |
| --- | ---: | ---: | ---: | ---: |
| 28.425 s | 10.67° | 0.34° | 0.06000 m/s | 0.001516 m/s |
| 28.975 s | 2.96° | 9.69° | 0.000000566 m/s | 0.29987 m/s |

Lean error first exceeds 3°, 5°, and 8° at approximately 28.585, 28.770, and
28.895 s in the inspected window. Rapid estimated shell/belt switching begins
around 28.900 s. Thus weak geometry and a large allocation residual occur before
substantial lean error and before the recorded burst of switching. Later larger
absolute tilt is part of the subsequent motion. This timing does not prove one
causal chain; it changes which controlled experiment is most informative.

**Interpretation.** Use different signals for different questions:

- Estimated contact geometry, shaft configuration, and requested velocity
  direction describe which travel motions are difficult to produce.
- Error from the intended balanced lean, together with falling/lean rate,
  describes balance urgency. Absolute tilt alone can penalize an intentional
  slope-compensating lean or miss a platform that is too upright for the slope.
- Contact-identity confidence and transition history describe whether the
  geometry and gain selection are trustworthy.

The previous adaptive candidate already uses configuration through the contact
Jacobian, but changes one scalar penalty on all normalized rates. It does not
independently weight singular directions or add a reference-relative balance
priority. Merely substituting tilt for that scalar is not an established fix.

**Recommended next experiment.** Build a controlled map of platform roll/pitch,
shaft phase, ground normal, support identity, and requested travel direction.
Separate valid patch interiors from shell/belt boundaries. Compare tilt-only
predictions with Jacobian-based reachable-motion predictions, then run short
matched closed-loop cases to separate poor geometry from balance recovery and
contact handover effects. Keep the existing LQR gains as the baseline.

Use the map to select one subsequent change: direction-specific relaxation of
infeasible travel, a smooth reduction of travel priority when reference-relative
lean error/rate grows, or transition-continuity treatment when support identity
is uncertain. Do not change all three at once. This refines the experiment order
proposed in I-10; it does not claim a new successful weight schedule.

Direction-selective filtering has precedent in
[Buss and Kim's inverse-kinematics work](https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/SdlsPaper.pdf).
That is background for a candidate, not validation of this rolling/balancing robot.

**Evidence:** [offline review and source-input hashes](docs/iterations/2026-11-25/tilt-configuration-review/review.json),
[analysis source snapshot](docs/iterations/2026-11-25/tilt-configuration-review/analyze.py.txt),
[follow-up manifest](docs/iterations/2026-11-25/tilt-configuration-review/manifest.json).
Baseline authority is reconstructed from float32 state/contact logs; its exact
original allocation residual was not logged and is not claimed recovered.

## I-12 — Execute the configuration-and-direction map

**Hypothesis.** The geometry and requested travel direction explain difficult
motion more precisely than platform tilt alone. Small configuration changes
near a shell/belt boundary may also change the available channels abruptly.

**Experiment.** Offline kinematics with roll/pitch from -20° to +20° in 5°
increments, shaft phase -180° to +180° in 5° increments, zero yaw and shell
material angles, and flat plus two 10° slope normals. Eight horizontal travel
directions request 0.06 m/s. This gives 17,739 configurations and 141,912
direction cases; four refined boundary scans add 6,560 samples. Synthetic
contact geometry stays entirely offline and is never given to a controller.

**Result.** At the same -20° platform roll and shell-B support, shaft -90° still
permits x travel but loses the entire requested 60 mm/s in y. One shell/belt
boundary shows a roughly 30.16 mm/s bounded-feasibility jump across only
±0.0001° of shaft phase. The selector changes available channels even when
pose changes continuously.

**Checks and limitation.** Geometry, unique direction coverage, opposite-direction
symmetry, phase periodicity, and bounded-residual consistency checks passed.
There are 15,914 clear patch-interior states; rim fallback candidates are
separately labelled and excluded from the interior interpretation because their
candidate plane-height spread reaches 1.666 mm. Kinematic feasibility does not
establish dynamic balance, friction feasibility, or actual motor capabilities.
Uniform grid fractions are not probabilities of failures during motion.

**Pipeline correction.** The first coarse smoke run computed geometry but failed
in plotting because `Axes.set` was given `linthresh`. The call was corrected
and the smoke/full map completed. The original failed log was overwritten;
the preserved issue record states that it is reconstructed, not an original
trace. The numeric-run and later plot-only source versions are both preserved.

**Decision.** Use configuration and travel direction for the next policy design;
do not substitute an absolute-tilt threshold for the existing geometry metric.

**Evidence:** [map summary](docs/iterations/2026-11-25/configuration-study/map_summary.json),
[directional example](docs/iterations/2026-11-25/configuration-study/figures/directional_example.png),
[boundary scans](docs/iterations/2026-11-25/configuration-study/figures/boundary_continuity.png),
[audit](docs/iterations/2026-11-25/configuration-study/map_audit.json),
[smoke issue](docs/iterations/2026-11-25/configuration-study/smoke_plot_issue.json).

## I-13 — Distinguish a continuous formula from continuous control

**Question.** Does the existing smoothly varying geometry coefficient make the
recorded transition commands smooth?

**Analysis.** Reconstructed the contact maps and compared per-step changes in
desired velocity, estimated support, Jacobian, coefficient, references, and LQR
commands in the saved baseline/adaptive event windows. No physics was rerun.
Counterfactual baseline coefficients are labelled as diagnostics, not commands
that the baseline actually used.

**Result.** Median normalized contact-map changes are about 128–140 times larger
at patch switches than between switches. Desired velocity remains gradual.
The active adaptive coefficient changes by as much as 0.001025 in 5 ms, even
within one patch during rapid loss of leverage. Its formula is continuous in
its scalar input but does not constrain its rate of change over time.

The bounded drive references stay within their declared acceleration limits,
while adaptive LQR-command changes reach 5.79 actuator bounds per step. All
six estimated dominant-patch switches in the inspected baseline window match
actual dominant-patch changes. This is not exclusively estimator misclassification.

**Learning and decision.** Smoothing a scalar penalty cannot by itself smooth a
hard contact-map/feedback transfer. Investigate the feedback handover without
freezing an old contact identity or imposing a blanket torque slew limit.
The observations identify a hypothesis, not a proven cause of the excursion.

**Evidence:** [continuity analysis](docs/iterations/2026-11-25/configuration-study/continuity_summary.json),
[continuity figure](docs/iterations/2026-11-25/configuration-study/figures/continuity.png).

## I-14 — Controlled short Gazebo comparisons (C40)

**Experiment.** Existing least-squares versus existing geometry-adaptive bounded
allocation. Flat ground and `z = tan(10°) * y`; phases 0.60 and π/2; nominal
fork-pitch offsets 0° and +3°; hold or world-x/world-y travel. Travel ramps
smoothly to 0.06 m/s, starting at 0.5 s. Every case lasts four seconds.
Eight holds use the common baseline because zero allocator history/request
gives identical allocation references; 16 moving pairs give 40 runs total.

Fork pitch is compensated by the opposite shaft-angle change, preserving
initial physical carrier/contact geometry. Observer initialization is reset
consistently in every case. The first 0.3 s is reported separately as a cold
observer window. Initial slope placement also gives approximately 20.83 mm of
body-center/reference offset, shared within each matched allocator pair.

**Result.** 40/40 completed, with 32,040 guarded controller calls. Initial states,
estimated geometry, time grids, and references match within numerical precision
inside allocator pairs. All 16 adaptive runs obey reference speed/acceleration
bounds; actual joint speed still reaches 25.51 rad/s despite a 20 rad/s
reference cap. These are mechanism tests, not Mars-route acceptance results.

At the side-slope pole with zero nominal pitch offset:

| Travel | Baseline RMS error | Existing adaptive RMS error | Estimated switches, baseline/adaptive |
| --- | ---: | ---: | ---: |
| World x | 16.26 mm | 16.36 mm | 0 / 0 |
| World y | 275.07 mm | 278.52 mm | 66 / 74 |

At phase 0.60 on the same slope, x is instead the difficult transient and y
remains modest. Difficulty depends on the evolving configuration and requested
direction; world y is not universally the weak direction. The adaptive bundle
changes bounds, effort/change costs, and scheduling together, so these
comparisons do not isolate the scalar coefficient alone.

The illustrated poor y run also changes heading by about 87.8°, versus 4.5°
for x. Heading is free in these controller settings. These are evolving dynamic
configurations, not four seconds at a fixed Jacobian; handover, yaw evolution,
and direction-dependent authority remain coupled.

**Design limitation discovered.** The nominal +3° fork perturbation preserves
the true initial contact point but changes the cold-start estimated point by
about 6.45 mm and changes the lean reference. Every initial reference-relative
lean error is below 1.3e-6°. Consequently these cases do not isolate a large
balance-error priority condition. Retain them as initialization-sensitivity
evidence; a future balance-priority test needs a separate warm-observer design.

**Decision.** No controller/default change. The short runs support a
configuration/direction/transition investigation, but do not demonstrate a new
smooth schedule or general robustness. Keep particle filtering deferred.

**Evidence:** [C40 analysis](docs/iterations/2026-11-25/configuration-study/controlled_analysis.json),
[all runs](docs/iterations/2026-11-25/configuration-study/controlled_runs.csv),
[matched pairs](docs/iterations/2026-11-25/configuration-study/controlled_pairs.csv),
[directional traces](docs/iterations/2026-11-25/configuration-study/figures/controlled_directions.png).

## I-15 — Next single policy experiment, proposed only

Test a smooth shell/belt feedback-transfer rule, keeping the current estimated
contact geometry, gain library, reference bounds, and allocator coefficients
fixed. This targets an observed feedback discontinuity rather than assuming a
more elaborate contact estimator is required first. Continuous blending may
weaken a necessary balance response, so compare attitude recovery, command
steps, saturation, tracking, and completion on the controlled cases before the
five trajectory regressions. Do not freeze the contact identity or reduce all
balance torque to obtain a smoother trace.

Direction-specific travel relaxation, a balance-error/rate priority rule, and
anticipatory configuration margins remain distinct candidates. Do not combine
them into this first handover test. No new weight law, feedback-transfer policy,
reference governor, or particle filter was implemented in I-12–I-14.

## I-16 — Correct the next-test priority: common shaft and hemisphere

**Status:** User correction and revised experiment proposal; no controller change
or new simulation run.

The user correctly pointed out that the original issue also involves the common
shaft and the loaded hemisphere rotating about different axes but producing
nearly parallel motion at the same ground contact. A shell/belt handover can
bring the robot into such a configuration, but a handover is not required for
that geometric loss of authority. The fixed-shell-B poses and directional map
in I-11/I-12 already demonstrate it. The saved 31.650 s event did occur at a
selected support transition; this does not make transition smoothing a remedy
for the same-contact geometry itself.

**Correction to the recommendation.** The assistant over-focused the next step
on the later contact/feedback discontinuity. I-15 remains a recorded hypothesis,
but it is no longer the first proposed experiment for the original problem.

**Revised next experiment.** Use the existing valid fixed-shell-B configuration
sweep as an allocator regression fixture, varying shaft phase and requested
travel direction without changing the support patch. Compare a candidate smooth
configuration/direction-aware allocation policy with the existing bounded
scalar-cost allocation under identical reference limits and history. Permit
velocity error in the poorly driven direction while retaining useful motion
in the well-driven direction. Large opposing shaft/hemisphere references should
not be required just to preserve an infeasible body-velocity request.

The body-motion reference used by feedback must also be consistent with what
the allocation can achieve. Smaller joint references alone leave the body
velocity/position loops pursuing the original motion. If a managed trajectory
or progress governor is tested, record nominal and managed progress separately
and require eventual destination completion; it must not hide tracking loss or
stop forever in a weak configuration. This is a proposed design consideration,
not an implemented governor or validated solution.

Check demand, attainable velocity, and balance response in the fixed-support
case first. Then assess shell/belt handovers as a separate regression. Neither
direction-aware weighting nor a contact estimator can create an instantaneous
drive direction absent from the current geometry; reconfiguration may also be
needed. Keep particle filtering deferred and preserve the existing baseline.

**Evidence reused, unchanged:** [fixed-support directional example](docs/iterations/2026-11-25/configuration-study/same_tilt_example.json),
[directional feasibility figure](docs/iterations/2026-11-25/configuration-study/figures/directional_example.png),
[original shaft/hemisphere reference event](docs/iterations/2026-11-25/allocation_event.json).

## I-17 — Implement directional allocation and accepted motion feedback

**Date/status:** 2026-11-25; implemented as an opt-in prototype, not promoted.
This follows the user's authorization to proceed with I-16. It addresses the
original common-shaft/hemisphere same-contact geometry before a separate
handover policy. Particle filtering remains deferred.

**Change.** Add `rolling_allocation='feasible'`: a normalized Jacobian SVD
assigns smooth .001–.005 modal speed costs (authority threshold .02, change
cost .001), retaining the declared `(20,20,20,.3,.3)` reference speed and
`(100,100,100,3,3)` acceleration bounds. Feed feedback the allocated horizontal
body velocity rather than the original infeasible request. Project travel
position error and nominal lean acceleration using the geometric modal
response. Preserve original timed goals and report their errors independently.
Initial position-error cap .05 m, projected catch-up gain 1/s, speed cap .06 m/s.
The existing gain-scheduled LQR, holding torques and global defaults remain.

**Scope.** Exact reference agreement applies to the supplied single-contact
horizontal kinematics. Multi-contact agreement is only with the load-weighted
mean; per-contact residuals are logged. The response used for position and
acceleration is unconstrained geometry, not the bounded solution's derivative.
Projected nominal acceleration is not the derivative of accepted velocity.
No autonomous reconfiguration, friction guarantee, sensor realism or physical
robot validation is claimed.

**Evidence:** [implementation, settings and source provenance](docs/iterations/2026-11-25/fixed-contact-allocation/README.md).

## I-18 — Fixed-support regression and warm-observer physics fixtures

**Date/status:** 2026-11-25; run and analyzed; mechanism verified within scope.

**Experiment.** An 8 s synthetic phase sweep at fixed -20° roll holds an
interior shell-B contact through all 1,601 samples. Compare LS, bounded scalar
adaptive, and feasible allocation for x, y and diagonal requests (.06 m/s).
All 14 assertions pass: bounded references obey speed/acceleration limits,
accepted velocity matches allocated kinematics, the missing y component is
rejected at the pole, and useful x motion remains. LS reaches 3.31 million
rad/s reference near the singularity. Both bounded variants can reach 20
rad/s; the new evidence concerns feedback-reference consistency, not a newly
created direction. The sweep externally restores phase; the rejected-y
velocity integral (about 53.65 mm) is not measured travel or autonomous recovery.

**Physics limitation retained.** Eight warm-observer Gazebo cases compare LS
and the initial feasible setting on a 10° side slope after identical .8 s
warm-up, without resetting the live estimator or physical state. Long .60 s
and short .16 s pulses in x/y keep actual shell-A support with zero handovers,
but both families fail the declared sustained-weak-geometry gate. For the
16 mm y request, achieved travel is only 8.5%/8.9% (LS/candidate); for the
4.4 mm request, 69.4%/63.7% at motion end. These are transient mechanism tests,
not evidence of completing a blocked destination. Preserve both families.
The initial `.venv` invocation lacked `gz` bindings and stopped before physics;
the micromamba Gazebo environment corrected setup, with the traceback retained.

**Evidence:** [fixed-support plot and warm videos](docs/iterations/2026-11-25/fixed-contact-allocation/README.md#mechanism-tests--i-18).

## I-19 — Fresh five-case Gazebo baseline and initial candidate

**Date/status:** 2026-11-25; ten route executions completed, analyzed, not promoted.

Compare identical original timed Mars paths, starting states, engine/terrain
settings and exact-state `hardware` measurement surrogate. Three figure-eight
phases (+.30,+.90,-1.00), triangle and out-and-back use guarded controller calls
that forbid simulator contact APIs. Reference bounds pass for every candidate.
Four of five moving-RMS errors improve, but +.90 regresses from 50.49 to
161.62 mm (peak 190.90 to 504.18 mm; attitude 8.71° to 14.71°). Neither family
passes all acceptance gates on any case. Completion means duration without a
fall, not adequate tracking or settling. Actual candidate joint speed reaches
45.81 rad/s despite bounded references.

**Finding.** The +.90 projected-reference RMS is only 35.35 mm while original
RMS is 161.62 mm, with 454 mm maximum separation of the references. Reporting
only the modified reference would hide the regression. Keep nominal metrics.
This campaign's -1.00 baseline RMS is 56.05 mm; do not substitute older D10/W20
baselines. Single runs per setting do not establish statistical robustness.

**Evidence:** [complete matched table](docs/iterations/2026-11-25/fixed-contact-allocation/README.md#trajectory-results--i-19i-21).

## I-20 — Catch-up and position-cap ablations; wider-cap regression

**Date/status:** 2026-11-25; three targeted and five V2 executions completed;
no setting promoted. Original failed trials remain intact.

At +.90, disable catch-up, widen the position cap to 1 m, then combine those
changes. Moving RMS becomes 45.80, 40.23 and 46.97 mm respectively; none passes
all gates. No-catch-up ends 50.19 mm from the goal; the combined trial ends
139.28 mm away. Widening alone improves the initial candidate's lag, so test
that setting (V2: gain 1/s, cap 1 m) across all five cases.

V2 improves RMS in three cases, but +.30 RMS becomes 64.31 versus 56.96 mm
baseline, peak 295.91 versus 154.28 mm; out-and-back RMS becomes 72.34 versus
35.57 mm, peak 444.49 versus 99.98 mm. All five final errors are below 50 mm,
but 0/5 pass all gates. Endpoints alone conceal excursions. The V2 +.90 case
was separately executed and produced a byte-identical saved rollout to the
wide-cap ablation; this is not an additional statistically varied trial.

**Evidence:** [ablations and annotated regression video](docs/iterations/2026-11-25/fixed-contact-allocation/README.md#trajectory-results--i-19i-21).

## I-21 — Balance-based travel priority; retain baseline and record limits

**Date/status:** 2026-11-25; implemented default-off, five executions completed,
analyzed; prototype not promoted. No further coefficient search in this task.

Retain V2 and scale travel requests/projected errors/nominal lean acceleration
smoothly by `1/(1+((lean_error+.1*lean_rate)/3deg)^4)`. Existing LQR gains and
holding torques stay in place. The unsigned lean-rate metric can also reduce
travel during recovery; this is not a stability certificate. Some attitude
peaks improve (+.90: 8.27° V2 to 5.77°), but original-path RMS is worse than
baseline in all five cases. Triangle alone passes all gates (1/5). Nominal
goals and timing remain unchanged; improved final distances do not erase lag.

**Validation.** The synthetic fixture passes 14 assertions. The selected
pre-guard regression passes 145 tests in 244.24 s; after the optional guard,
the final targeted integration passes 110 tests in 50.01 s, including 46
feasible-reference tests. Counts overlap and are not a full-repo suite or an
additive total. One initial guard test expected suppression for a tilted pose,
but the startup observer's inferred normal made that pose match its intended
lean, so priority correctly stayed at 1. Supplying the fixture's intended flat
normal resolved the test without changing control. The setup failure in I-18
and test-fixture correction are recorded as iteration evidence; the latter's
initial failing stdout was not saved as a separate artifact.

**Decision.** Keep `least_squares` and the guard off by default. The original
same-contact reference inconsistency now has an implemented, kinematically
verified treatment, but the overall robot-level failure remains unresolved.
Twenty-three Mars executions produced 22 distinct NPZ payload hashes and
240,423 guarded controller calls; eight warm fixtures are separate. No change
here establishes autonomous escape from a persistent missing drive direction.
The next design question is deliberate configuration recovery/progress while
preserving balance, informed by these retained counterexamples. It remains
proposed, alongside the separate handover investigation; no particle filter
or new LQR has been added.

**Evidence:** [presentation record, plots, source manifests, tests and media](docs/iterations/2026-11-25/fixed-contact-allocation/README.md).

## I-22 — Proposed next study: separate wrench, contact model and control

**Date/status:** 2026-11-25; recommendation following the user's assessment of
I-17–I-21. Proposed only: no controller implementation or new simulation run.
The existing experimental settings and default are unchanged. Earlier
presentation archives remain frozen at their recorded stages.

**Priority correction:** I-23 below reviews the prior accuracy evidence raised
by the user and de-prioritizes this broad observer-first study. The proposal
is retained here as history, not the current first recommendation.

**Question.** Does better contact information materially improve the original
weak-direction response, or does the controller/contact model still fail with
accurate inputs? Kinematic allocation consistency alone does not establish
dynamic balance or explain the trajectory regressions. Current evidence also
includes real physical support changes; do not label all switching estimator
chatter or treat handover as the original same-contact mechanism.

**First experiment.** Keep the baseline controller, gains, actuator limits,
nominal goals and reference policy fixed. Compare normal momentum-observer
outputs with exact simulator net ground force/moment passed through the SAME
SupportLocator and ContactEstimator. Align wrench origin, frame and sampling
interval, preserve identical warm controller/filter history, and record the
injection point. This isolates wrench estimation more narrowly than changing
the entire controller mode or injecting all true contacts at once.

Use three separate conditions: a warm single-hemisphere weak-direction request,
a well-conditioned same-hemisphere control, and one isolated shell/belt crossing.
This gives six initial screening executions, not a robustness qualification.
Verify actual support, load and directional authority over each evaluated
window. The earlier warm fixture did not sustain weak geometry; do not count
another exit from the weak band as proof of persistent rank-loss recovery.
Avoid physical state resets, pinned shafts or imposed contacts that conceal
the actual balancing behavior. Warm-prefix equality and baseline repeat
variability must be checked before attributing small differences to the input.

**Conditional second comparison.** If exact wrench does not explain the
failure, separately supply true contact points/normals/load shares using the
same downstream conventions. This deliberately changes the locator/contact
representation as well as its accuracy, so label that contrast separately.
It is a diagnostic use of simulator truth; the intended controller retains
inputs that could eventually be estimated from robot measurements.

**Outcomes and decision.** Evaluate reference-relative lean/rate recovery,
original-goal progress/error, actuator saturation and command steps. Improvement
with exact wrench implicates wrench/normal estimation, not automatically a
need for particle filtering. Additional improvement with true contacts points
toward locator/geometry/contact representation. Comparable failure even with
true contacts prioritizes balance/reference/actuation dynamics and feasible
configuration recovery; it does not prove any one controller replacement.
Do not infer dynamic controllability solely from the horizontal drive Jacobian.
Select the next policy from these contrasts before another weight search.

**Rationale/evidence:** [I-17–I-21 results](docs/iterations/2026-11-25/fixed-contact-allocation/README.md),
[continuity audit and its causal limits](docs/iterations/2026-11-25/configuration-study/continuity_summary.json),
and [MIT notes on contact dynamics](https://underactuated.mit.edu/contact.html).
The literature supplies the modeling distinction between contact modes and
continuous dynamics; the proposed experiment and priority are our inference
from this repository's results, not a literature-validated fix for this robot.

## I-23 — Accuracy was already validated; correct the next-step emphasis

**Date/status:** 2026-11-25; user correction and review of existing evidence.
No new physics run, test, estimator or controller change. I-22's broad
observer-first experiment is not the current priority.

**Correction.** The user correctly recalled that we had already checked
contact estimation against simulation truth. The assistant's I-22
recommendation gave that evidence too little weight. Good point/normal
accuracy does not explain away every possible estimation effect, but the
existing results do not justify treating large estimation error as the leading
explanation for the original geometric failure.

**Verified evidence and scope:**

- Combined estimated-contact MuJoCo hardware-mode ramp run: observer force
  median error 0.00101 N and ground-normal RMS error 0.0832°. The hills run
  gives 0.00251 N and 0.2448°. These use exact simulated state/model; they are
  not physical sensor/model-mismatch tests.
- Passing hills/washboard locator tests require dominant-patch agreement
  above 98%, median load-share error below .001, and single-dominant-patch
  point-error median below .2 mm / 95th percentile below 2 mm. These isolate
  the locator using exact supplied wrench; do not present those tolerances
  as end-to-end observer accuracy on every terrain.
- In the original Gazebo +.90 failure window at 31.655 s, logged equivalent
  point error is 0.1518 mm and normal error 0.0280°. This is one instant,
  adjacent to the extreme-reference event, not a bound for the whole window.
  Full-run point-error p95 is 7.03 mm; window maximum is 25.13 mm.
- In a separate adaptive-regression onset at 28.975 s, point error is
  0.3155 mm and normal error 0.0198° while lean error is already 9.69°.
  Estimated support is belt A while instantaneous truth is shell A. Small
  equivalent-point error need not imply correct instantaneous drive-surface
  selection. Conversely, all six estimated switches in the inspected baseline
  continuity window match actual dominant-patch changes.
- The V-groove fixture still exposes a multi-contact representation limitation:
  even exact net wrench can yield one equivalent point over 40 mm from either
  true contact. Keep this separate from ordinary single-contact accuracy.

**Decision.** Retain the estimator for the next controller investigation.
Prioritize its dynamic balance/reference response in the original same-contact
weak-direction condition; assess shell/belt feedback transfer separately.
Use an oracle comparison only as a targeted sensitivity check if a particular
event's existing accuracy data warrants it. This changes the investigation
priority; it does not establish one cause or validate a replacement controller.
Particle filtering remains deferred. Existing source and presentation archives
are unchanged; this correction is a later addition to the research record.

**Evidence:** [preserved accuracy reports and manifest](docs/iterations/2026-11-25/contact-accuracy-review/manifest.json),
[locator test](tests/test_hardware_mode.py),
[separate observer impulse tests](tests/test_momentum_observer.py),
[adaptive event](docs/iterations/2026-11-25/adaptive_event.json), and
[continuity evidence](docs/iterations/2026-11-25/configuration-study/continuity_summary.json).

## I-24 — Targeted support-disagreement audit and saved-state command probe

**Date/status:** 2026-11-25; implemented, run offline and analyzed following the
user's authorization to investigate the quoted shell-A/belt-A event. No physics
or controller change in this stage. Original files and older archives retained.

**Question.** How long does the disagreement last, and how much does it affect
the balance command? Revisit the W20 adaptive-bounded figure-eight, phase -1,
using its saved states and exact archived feedback-law source.

**Timing correction.** Rows contain state, estimates and the next command
before stepping, so this is not a one-row logging offset. However, Gazebo's
reported contact is from the last completed 1 ms physics step; the observer
reconstructs the preceding 5 ms interval wrench and filters it at 100/s
(10 ms time constant). A different sampled support label is therefore a
support-information disagreement, not automatically geometric misclassification.

**Observed duration and order.** The 28.975 s label difference occupies one
sample; labels agree at 28.970 and 28.980. Its sample-held indicator lasts
5 ms, not proof of continuously wrong support between samples. In 28.8–29.45 s,
30 of 130 loaded comparisons disagree (150 ms sample-held), with 18 estimated
and 30 last-substep-truth switches. Lean error already exceeds 3° at 28.585 s,
5° at 28.770 and 8° at 28.895; the first sampled disagreement in this transition
window is 28.925. The recorded disagreement burst follows the initial lean
growth. Both load-share margins are 1 at the quoted event; that margin is not
a calibrated confidence measure.

**Geometry caveat.** At 28.975 s, the inferred point lies about 12.59 micrometres
inside the modeled belt band and the true point 16.34 micrometres inside the
shell band. Simply relabeling the same inferred point would violate its patch
definition. First isolate feedback load routing; treat a complete valid
contact-record substitution as a separate broader intervention.

**Validated fixed-state counterfactual.** Across 141 saved states, native
feedback reconstruction passes its checks (maximum LQR reconstruction error
1.33e-5 in command units). Replace only feedback support shares with last-step
truth, preserving inferred total load and all saved references/geometry. At
28.975 s, belt-A request changes -1.7065 to -0.04782 m/s; shell-A torque request
changes -0.06144 to +0.68338 N m, clipped at +0.6 N m. Demand moves onto the
loaded shell but saturation remains. Requested saturation occurs in 90/141
native versus 86/141 independent counterfactual states. These corrected
commands were not integrated; they do not demonstrate improved recovery.

**Evidence:** [targeted presentation/evidence index](docs/iterations/2026-11-25/support-identity-probe/README.md).

## I-25 — Four matched Gazebo runs: targeted feedback and full-record oracles

**Date/status:** 2026-11-25; four executions completed and analyzed. Diagnostic
comparisons only; no new deployable controller or default change.

**Conditions.** Same Mars figure-eight at phase -1.00, Gazebo/DART, exact-state
`hardware` surrogate, adaptive bounded allocation from the W20 event. Here
"baseline" means that existing experimental setting, not global least-squares
control. Gain library, path timing, initial conditions and actuator bounds stay
fixed. Preserve warm observer/controller/simulator history with no reset.

The declared intervention computes commands at 28.900–29.385 s inclusive,
whose last hold ends at 29.390 s. Collect actual support loads at all five
1 ms substeps per control interval in 28.8–29.5 s for every branch. No command
changes occur between those substeps. Fresh baseline saved float32 qpos, qvel,
commands, applied inputs, estimated loads and goals exactly match the historical
run over all 44 s. This is output reproduction, not a claim that every original
uncommitted source byte was recovered.

**Interventions.** First replace only feedback load shares, preserving inferred
total load, using (a) last-1-ms truth or (b) the full preceding-5-ms mean. Both
omit the observer's exponential wrench filter; estimated records, rolling feedforward and
synchronization stay native. Then test (c) the full valid last-step contact
record bundle, remapped by name onto the contact-free mirror. That changes
points, forces/load shares, rolling allocation, feedback, synchronization and
slip/rim inputs. The observer wrench remains native; its downstream normal/
friction filters can respond to changed slip/rim inputs. The latter comparison
does not isolate identity alone. Outside the window, return to native inputs;
physical and retained controller history naturally carry intervention effects.

| Full 44 s run | Moving RMS, mm | Peak path error, mm | Final error, mm | Peak reference-relative lean, deg |
| --- | ---: | ---: | ---: | ---: |
| Existing adaptive baseline | 77.08 | 317.78 | 87.66 | 13.91 |
| Last-step feedback shares | 73.54 | 311.58 | 34.44 | 14.48 |
| Interval-mean feedback shares | 75.11 | 340.87 | 206.53 | 16.76 |
| Complete last-step contact records | 79.52 | 322.67 | 48.61 | 14.56 |

**Outcome.** All four complete; all four fail existing acceptance gates. The
last-step feedback branch improves some tracking quantities but worsens peak
lean; the mean-share branch worsens peak error, peak lean and destination recovery.
Complete contact records improve final error but worsen RMS, peak error and
peak lean. Better endpoint accuracy alone is not acceptance. These single-case
diagnostic trials do not qualify general performance or a new estimator.

During the intervention itself, peak lean is 13.91° baseline, 14.48° last-step
feedback, 14.35° mean feedback and 14.56° complete records. Requested-saturation
fractions fall from .908 to .816/.837/.857, but immediate peak lean error does
not improve. Window lean RMS decreases slightly for mean feedback and complete
records; this is a tradeoff, not uniform deterioration. The complete-record
bundle differs from its own native locator
by up to 9.15 mm in equivalent point and 95.27 N in normal load during the
window; this is a broad instantaneous-truth versus filtered-estimate contrast,
not an isolated identity-label change.

At the original 28.975 s baseline sample, preceding-5-ms mean support is also
100% shell A (about 22.02 N), so that particular disagreement persists when
comparing with interval-mean truth. Wrench filtering and hard geometric patch
selection remain different operations from averaging true load shares.

**Validation and retained failure.** Four simulations exercise command-time
input guards and intervention/invariance assertions. Source stages, full-
precision warm-prefix comparisons, scope checks and first divergence times
are in the comparison report. There are 35,204 controller calls and 700 new
physics-substep load samples per run; these are not additional unit tests.
The first comparison analysis selected an oracle shadow even outside its
active window and failed an assertion. Correcting that analysis selection
resolved the check; failed output is preserved and physics was not rerun.
An additional analysis-only precision correction replaces a float32-derived
median timestep with the validated .005 s control period. Elapsed timestamps,
sample-indicator duration and actual held-command duration are now distinct;
the terminal observation is not counted as actuated. The previous analysis
stage is retained, with no physics rerun.
The fourth run has a later harness source snapshot; post-run documentation/
metadata clarifications are distinguished from exact launch sources.

Probe archives retain per-support and equivalent-point/load summaries, record
counts and force differences. Individual raw contact-record dictionaries and
all per-contact normals were not serialized; source and scope are recorded.

**Decision/limits.** The support-information difference demonstrably changes
commands. Correcting the selected feedback path, and then the full contact
bundle, in this late window does not resolve the excursion. This does not
rule out effects of earlier estimation errors, timing, or other contact
episodes. It also does not prove a particular dynamic-control or configuration-
recovery policy. Keep estimator and defaults unchanged; prioritize the
already-observed earlier balance/weak-geometry response when selecting the next
controller experiment. No particle filter or contact-smoothing policy is
adopted from this probe.

**Evidence:** [reports, comparison plots, videos, source stages and reproduction](docs/iterations/2026-11-25/support-identity-probe/README.md).

## I-26 — Proposed alternative: constrained predictive balance control

**Date/status:** 2026-11-25; recommendation requested by the user after I-25.
Proposed only: no MPC implementation, new test or simulation in this entry.
Existing estimator, controller and defaults remain unchanged. Earlier bundles
retain their recorded source/results; this proposal is a later addition.

**Rationale.** Instantaneous allocation/reference changes and the selected late
contact-input corrections did not consistently improve balance and tracking.
This supports testing a different control formulation, without establishing
that LQR or estimation is the sole cause. The current LQR already uses a
dynamic model. The proposed difference is optimizing a bounded sequence of
physical inputs over predicted state evolution, including input constraints
inside the optimization and allowing a temporary configuration/position change
whose benefit occurs later. An inverse rolling Jacobian is not a dynamic
controllability or balance-recovery model.

**Candidate.** A short-horizon constrained MPC prototype predicts platform
tilt/angular rate, body motion, common-shaft phase and relevant drive rates.
Optimize the actual simulated inputs: three motor torques and two ideal belt
surface-speed commands. Do not substitute arbitrary desired body acceleration
or pretend the belt inputs are torque-controlled motors. Retain the existing
LQR as the comparison and available fallback. Include balance, original-goal
progress, normalized input demand and command changes in the objective, with
the existing actuator limits. State/lean restrictions may need explicit slack
to report infeasibility rather than invent an attainable action. MPC does not
restore a missing instantaneous drive direction or guarantee stability merely
by its name.

**Small first experiment.** Reuse a valid warm-start same-hemisphere fixture
on simple terrain: weak world-Y request and a strong world-X control, with
the same .8 s observer warm-up and .6 s / 16 mm nominal motion pulse. Extend
recovery long enough to measure arrival at the retained original goal. Compare
one declared MPC setting with existing LQR before any broader route sweep.
A tentative prediction horizon is .3–.5 s, subject to short-rollout model
validation and measured solve cost, not an assumed real-time capability.

Warm observer/controller history, goals, actuator limits and plant assumptions
must match. No prescribed phase reset, pinned support or forced upright state:
allow the robot to move/reconfigure to balance. Record actual contact and
directional authority over time; the earlier warm fixture did not sustain weak
geometry and cannot become such evidence just by changing the controller.
The predictor must use its model and estimated support/ground, not live Gazebo
contact truth. Validate its predicted response locally before tuning policy
weights or interpreting a poor closed-loop trial.

**Go/no-go.** Predeclare balance recovery and original-goal error criteria.
Require useful progress/recovery in weak Y without worse peak lean or a
material strong-X regression; a controller that simply stops travel does not
pass. Report both original-clock error and eventual goal completion, actual
actuator-limit occupancy/speed, predicted-versus-measured motion, solve time,
infeasibility and fallback usage. Passing input bounds alone is not success.
Only after a convincing small-case comparison test the earlier five-route
set and then contact transitions. Preserve unsuccessful trials and fixed
candidate settings instead of starting another broad coefficient search.

**External context and limitation.** [MIT's trajectory-optimization/MPC notes](https://underactuated.mit.edu/trajopt.html)
describe dynamic prediction with input/state constraints.
[Karachalios and Abbas's ballbot predictive-control study](https://arxiv.org/abs/2402.12092)
demonstrates a related stabilization/reference-tracking formulation. These
support the method as a candidate; they do not validate our hemisphere/belt
mechanism, changing-contact model or proposed implementation. The recommendation
is an inference from this repo's results. Particle filtering remains a separate
estimation direction and is not the first change in this proposed comparison.

## I-27 — Implement estimated-plane dynamic prediction and constrained MPC

**Date/status:** 2026-11-25; implemented and unit-tested following the user's
authorization of I-26. Experimental modules and harness only; existing controller
defaults remain unchanged. OSQP is an optional `mpc` dependency, not a new
requirement for ordinary runs.

**Predictor.** Copy the measured-state model into private MuJoCo model/data,
enable its own physical contacts, and pose a plane from estimated point/normal.
Fit only the private plane offset within +/-3 mm to the inferred normal load.
No force is injected, no live terrain/contact truth is read, and no physical
robot/simulator state is reset. Optimize actual three torque and two ideal
belt-speed inputs. Private actuator clipping is disabled for finite differences;
the optimizer owns the real input bounds. Integration state is reset
deterministically between independent derivative evaluations.

**Initial optimizer/controller.** Condensed affine MPC, 20 stages x .02 s,
replanned every .02 s with observer updates every .005 s. Normalize costs on
body position/velocity, roll/pitch/rates, rotor rates, physical inputs and input
changes. Yaw and cyclic joint-position costs are zero. Height/normal-speed
coordinates follow the estimated plane. Native LQR is retained as shadow and
fallback; successful MPC directly commands final physical inputs without later
synchronizer/heading/fade modification. Bounds are hard; tilt and slew are
costs, not guaranteed hard constraints. A finite QP is not robot-level success.

**Validation.** Initial predictor 12 tests and optimizer 29 tests pass together
(41 tests). The selected Gazebo-environment integration passes 51, including
those tests and hardware-mode regressions. Counts overlap. An initial optimizer
test expected a negative command while a large previous positive input and
change cost correctly favored the positive bound; correcting that fixture did
not change optimization math. The failed stage is preserved.

On ten recorded warm X/Y states, replaying applied inputs through the estimated
plane model gives maximum 20 ms XY/attitude errors .0302 mm/.00774° and 100 ms
.374 mm/.1074°. This validates those local recorded-command predictions, not
aggressive .4 s optimized plans or general contact transitions. The predictor
and optimizer have separately preserved source/test stages.

**Evidence:** [MPC experiment record](docs/iterations/2026-11-25/mpc-balance/README.md).

## I-28 — Initial affine MPC: balance improves, original goal still fails

**Date/status:** 2026-11-25; four matched Gazebo executions completed and
analyzed; no candidate promoted.

Use the same .8 s LQR/observer warm-up on a 10° side slope, phase pi/2, then
request a .6 s / 16 mm pulse in weak world Y or strong world X and allow 4 s
recovery (5.4 s total). Both branches anchor the nominal body-center path once
to the measured center at .8 s. The original goal then stays fixed; no later
reference translation, prescribed phase change or physical state reset.
Exact warm-prefix state/input/observer comparisons and activation-state checks
pass. State measurements are still exact simulation surrogates, not hardware.

| Case | Active path RMS mm | Peak reference-relative lean deg | Final original-goal error mm | Final travel toward +16 mm goal |
| --- | ---: | ---: | ---: | ---: |
| Y LQR | 235.63 | 9.36 | 98.83 | -74.47 mm |
| Y affine MPC | 20.07 | 1.77 | 25.08 | -8.75 mm |
| X LQR | 10.37 | 1.39 | 5.30 | 15.52 mm |
| X affine MPC | 13.58 | .92 | 1.79 | 15.27 mm |

Y improves lean integral from 13.57 to .615 degree-seconds and solves every
generated plan without fallback, but ends displaced opposite the requested
direction, behind its starting position. This describes displacement, not
the sign of its final instantaneous velocity.
It fails the predeclared <=5 mm goal criterion. X improves final error and peak
lean but regresses active path RMS by about 31% and uses LQR fallback for
628/920 actuated active samples (68.26%). It fails the tracking/fallback gates.
All four runs complete without a fall; neither MPC case passes the protocol.
Fallback-assisted results must not be credited as MPC-only performance.

Planning cost is measured offline: successful-plan median update about .36 s
for Y and .43 s for X versus .02 s simulated replanning. X's all-update median
about .009 s is misleading because early calibration failures skip planning.
Do not present the implementation as real-time control.

**Model lesson.** Optimized-plan nonlinear replay shows much larger .4 s
disagreement than local recorded-command tests: Y p95 XY/rotation disagreement
about 13.85 mm/6.69°, X 33.99 mm/18.79°. A frozen local model can miss the
phase-dependent future control authority needed for goal recovery. Preserve
the improved balancing result and failed destination/tracking outcomes together.

**Evidence:** [initial cases, reports and videos](docs/iterations/2026-11-25/mpc-balance/README.md).

## I-29 — Investigate calibration failures; reject a gate-only change

**Date/status:** 2026-11-25; offline audits plus one new calibration-only X
Gazebo execution completed and analyzed. No cost-weight search or adoption.

The strict .2% static load-fit gate rejects 156/231 initial X plans. At four
exact failed states, normal-force versus plane-offset curves are deterministic
and monotone but jump across contact admission (up to 9.52 N across a 10 nm
scan interval). Nearest-load residuals of roughly .4–1.72 N occur at micrometre
offsets, far from the +/-3 mm limit. There is no ordinary root-fitting bug.

Replaying actual commands from those states still gives max 20 ms errors
.0370 mm/.0292° and 100 ms .2204 mm/.1250°. Thus a strict static-force fit
alone over-rejects some good nominal dynamic predictions. However, finite-
difference A matrices near the force gaps change drastically with epsilon:
spectral radii and long-horizon amplification can be enormous. Nominal
prediction accuracy does not establish derivative/model-planning accuracy.
Dropping normal-height/normal-velocity coordinates did not fix this in an
offline test; that proposed reduction was not adopted.

Test one engineering change only: permit a bracketed nearest-load fit with
residual <=10% of estimated load, away from the offset bound, retaining the
strict-fit diagnostic. Keep affine cost/horizon/control settings unchanged.
Reuse the original X LQR baseline, explicitly not a new baseline execution.
Fallback falls to 28/920 samples (3.04%), but final goal error is 29.54 mm,
path RMS 19.73 mm and peak lean 3.82° versus baseline 5.30 mm/10.37 mm/1.39°.
This trial fails. Do not adopt gate relaxation by itself. A duplicate Y run
was unnecessary because every original Y plan already passed the strict gate.

An additional solver correctness check accepts backend success only when a
normalized external box-KKT stationarity test passes. A mock stale-Hessian
backend verifies rejection; no PSD repair or objective rescaling is hidden.
Retrospective checking finds none of 304 accepted initial plans would fail
the new gate. That does not certify their model accuracy. LTV/KKT solver
tests and previous source snapshots are separately preserved.

**Decision.** Preserve the rejected gate-only trial. The next targeted change
is trajectory relinearization with explicit nonlinear candidate scoring,
rather than another weight adjustment or reliance on QP status alone.

**Evidence:** [force/derivative audits and gate-only trial](docs/iterations/2026-11-25/mpc-balance/README.md).

## I-30 — Trajectory relinearization and nonlinear plan screening

**Date/status:** 2026-11-25; implemented, two targeted executions completed and
analyzed. No default change; both candidates still fail original-goal recovery.

Retain the .4 s horizon, .02 s stage/replanning periods, costs, limits, goals
and estimator. Recompute stage-dependent dynamics along the nonlinear warm
trajectory in a common root tangent chart. Evaluate Jacobians at nodes
0/5/10/15/19 and interpolate between them; retain exact nominal nonlinear drift
at every one of 20 stages. This is an explicitly approximate five-knot SQP
model, not a claim to exact hybrid/contact optimization.

At the first plan only, include two bounded predicted torque seeds: common-
shaft +/- .03 N m for .12 s. They never impose a pose or phase on the physical
plant. Refine seeds/warm start with one QP step, evaluate line-search fractions
1/.5/.25 with the private nonlinear dynamics, and select the lowest finite
nonlinear cost among the bounded sequences. Later updates shift the previous
plan and repeat one refinement. Record seed/warm/SQP command-source counts,
QP failures and actual fallback separately. An accepted warm/seed sequence is
not a solved QP or a stability certificate. Use the audited nearest-load gate
with its remaining derivative limitations visible.

Optimizer LTV tests use independent uncondensed-KKT examples and preserve
bit-identical LTI outputs on tested cases. Predictor tests check common-chart
derivatives, exact nominal replay and interpolation knots. Initial versions,
failed fixtures, force/derivative audits and new launch snapshots are retained.
Weak Y and strong X are the same matched fixtures; the original LQR baselines
are reused and their histories must match. No further policy/weight search is
planned in this experiment.

**Results versus the reused original LQR baselines:**

| Case | Active path RMS mm | Peak reference-relative lean deg | Final goal error mm | Final travel toward +16 mm |
| --- | ---: | ---: | ---: | ---: |
| Y trajectory MPC | 19.63 | 1.72 | 24.97 | -8.79 mm |
| X trajectory MPC | 9.18 | .84 | 8.16 | 8.87 mm |

Both finish without physical failure and with zero LQR fallback. Each accepts
230 actuated nonlinear sequences, with 232 solved actuated QP calls (three
initial seeds), not 232 independent accepted plans. Counts including the
unactuated terminal observation are 231 accepted plans/233 QP calls. Y applies
900 SQP-refined and 20 warm-sequence control intervals; X 908/12. No initial
seed sequence alone is applied. Peak lean and active path RMS improve in both
directions, but neither meets the original <=5 mm destination criterion. No
broader Mars suite or default promotion follows these failed small-case gates.

For chosen plans, private affine/nonlinear .4 s disagreement p95 improves to
Y .247 mm/.079° and X .537 mm/.197°. This is internal plan consistency, not
full-horizon validation against Gazebo truth. Median update cost is about
1.64 s/Y and 2.02 s/X per .02 s simulated replan: explicitly offline. Current
integration passes 69 selected tests (43 optimizer +16 predictor +10 existing
hardware-mode tests), overlapping earlier stages, not a full-repo suite.

**Remaining question.** Saved Y nonlinear plans themselves forecast retreat
from the goal during recovery, even as they improve the declared aggregate
cost. This is not solely unexpected plant drift. The finite-horizon objective,
terminal tracking design, local optimization and feasible recovery trajectory
need further investigation; neither physical goal infeasibility nor a specific
replacement objective is established. Preserve the real balancing improvement
alongside the failed goal test. No further controller/weight search in this task.

All seven new Gazebo executions are retained: two initial baselines, two initial
MPCs, one gate-only X trial and two trajectory MPCs. Later comparisons reuse
the initial baselines explicitly. Exact warm histories, input bounds and
diagnostic-component reconstruction pass. All motion pulses retain actual
shell-A support, but none sustains the declared weak-authority band throughout
peak demand. Do not claim permanent-singularity recovery or hardware robustness.
Post-run CLI/error-path/metadata clarifications are distinguished from seven
immutable prelaunch source snapshots; physical control math is unchanged.

**Evidence:** [MPC iteration/evidence index](docs/iterations/2026-11-25/mpc-balance/README.md).

## I-31 — Proposed next experiment: reach and hold a consistent goal state

**Date/status:** 2026-11-25; recommendation after the user reviewed I-30 as
promising. Proposed only; no new controller, equilibrium solve or simulation
performed in this entry. The I-27–I-30 presentation pack remains frozen.

**Observed motivation.** After the nominal motion pulse has stopped, chosen Y
plans sometimes predict increasing goal distance: at 1.4 s about 6.39 to
9.69 mm, and at 2 s 11.88 to 15.82 mm. Thus this behavior is present in the
controller's own nonlinear forecast, not solely unexpected plant drift. Slowing
the path clock alone does not address a rest-goal tracking problem.

**Concrete design concerns, not proven causes.** The target builder combines
goal XY with current height/internal configuration, inherited analytic lean and
zero rates without verifying bounded-input equilibrium. The effort cost
penalizes absolute input toward zero, while a slope can require nonzero holding
torque. Therefore arriving at the desired rest state is not necessarily the
zero-error/zero-regulation-cost operating point of the existing formulation.
Neither concern proves why the observed trajectory retreats.

**One scoped next experiment.** From preserved post-pulse states and the same
estimated plane, check whether the original goal/rest reference admits bounded
holding inputs. Evaluate all acceleration residuals, especially unactuated
base rows, support/slip feasibility and short hold drift. If inconsistent,
find a nearby balanced pose/configuration and holding input with original goal
XY fixed. Check local recovery/stabilizability rather than accepting a static
fit alone. No reset or prescribed phase change is applied to a live run.

Then compare one equilibrium-centered tracking formulation: track the verified
state and holding inputs, penalize unnecessary input deviations, and derive a
terminal value from its local dynamics where valid. Keep the estimator, horizon,
stage-weight magnitudes, actuator bounds and original goal/timing fixed. An
equilibrium does not establish reachability from the current state or within
the .4 s horizon; do not impose an unjustified hard arrival deadline.

Re-run the same warm X/Y cases and retain <=5 mm final original-goal error,
no worse peak lean, <=5% fallback and no >10% strong-X path-RMS regression.
Temporary retreat required by balancing remains allowed; stopping or ending
far from the goal does not pass. If the existing reference already holds
accurately, focus the contrast on terminal value/recovery planning instead of
declaring it infeasible. Disturbance/offset estimation is a later branch if
the model can hold the correct target but Gazebo shows systematic unpredicted
drift. Runtime optimization and broader terrain trials follow functional
goal-recovery success.

**Evidence:** [saved own-model goal forecasts](docs/iterations/2026-11-25/mpc-balance/evidence/trajectory/predicted_goal_progress.json),
[target builder and nonlinear cost](scripts/run-mpc-comparison.py), and
[optimizer input cost](src/spherical_wheel/predictive_control.py).
[Kuntz and Rawlings's tracking-MPC treatment](https://sites.engineering.ucsb.edu/~jbraw/jbrweb-archives/tech-reports/twccc-2024-04.pdf)
supports steady-state state/input targets and corresponding regulation costs.
Its convergence assumptions are not established for our nonsmooth contact
model; it supplies design context, not a guarantee for this proposed robot test.

### I-31 authorized follow-up — implemented; five-anchor private audit completed

**Question/change.** The user authorized the proposal. Added optional physical
input-reference tracking and an added terminal quadratic on final state and
normalized input error, including cross terms for a command-change-aware tail.
Default solver behavior stays exact in six preserved constant/LTV comparison
calls. Added a bounded equilibrium finder and independent forward-hold audit;
these do not activate a new closed-loop controller.

**Fixed conditions and source.** Reused I-30 trajectory-MPC X/Y states, original
destination and estimated supports, not new trajectory executions. Each anchor
keeps its calibrated plane fixed while fitting all five bounded inputs and
making one nearby height/tilt/shaft-phase fit. Pose bounds are ±3 mm, ±0.08 rad
tilt and ±0.35 rad shaft phase. There is no live-state reset or estimator change.
The protocol and exact source are preserved before the source-backed audit.
The root pre-change harness and predictor agent's later snapshot are labeled
separately because the latter already includes optional objective hooks.

**Predeclared prerequisites.** Over 0.2 s, peak XY drift <=0.2 mm, attitude
change <=0.1°, body speed <=2 mm/s, angular speed <=0.02 rad/s and each internal
rate <=0.05 rad/s, plus valid support and physical input bounds. A separate
componentwise raw-acceleration threshold is recorded; every selected candidate
already fails the hold limits, independently of that extra condition.

**Observed negative result.** No verified target in five saved configurations:

| Anchor | Best-found peak XY drift | Peak attitude change | Peak body speed |
|---|---:|---:|---:|
| Y1.4 s | 1.513 mm | 0.608° | 18.18 mm/s |
| Y2 s | 1.394 mm | 0.552° | 16.72 mm/s |
| Y3 s | 1.384 mm | 0.561° | 16.49 mm/s |
| Y5 s | 1.224 mm | 0.501° | 14.50 mm/s |
| X2 s | 0.986 mm | 0.426° | 11.99 mm/s |

All five best-found candidates retain positive support and bounded commands;
all fail position, attitude and rate limits. Nearby solves do not improve the
declared hold-violation score. A separate properly scaled Y2 search converges
numerically but also fails: 0.995 mm /0.505° at 0.2 s and
8.114 mm /4.248° at 0.4 s. Preliminary Y2 fits using different residual scaling
and a root cross-check are retained, not substituted for the five-anchor audit.
These overlap the same saved Y2 state and are not new independent trajectories.

**What this establishes/limits.** Current best-found rest targets are not
verified operating points of the private prediction model under the declared
limits. Local nonsmooth least-squares fits, with mixed-unit acceleration
residuals and bounded nearby configurations, do not prove physical
unreachability. Zero-acceleration inverse dynamics requires about 3.17 N of
unactuated tangential base force at Y2; low-speed private contact behavior is a
specific concern, not an established sole cause of I-30's retreat.

**Decision.** The prerequisite fails. Do not derive a terminal value around an
unverified equilibrium, claim local equilibrium recovery, or launch the
equilibrium-based MPC performance candidate. Retain tested optional objective
support as preparation. A separately declared open-loop Gazebo/private-model
hold comparison investigates the contact-model concern; its explicit diagnostic
initialization is not a reset of an ongoing trajectory test.

**Verification/progress preservation.** The solver passes 61 tests in both
environments (same tests, not additive), including independent multistage KKT
and nonzero input/cross-tail checks. An overlapping selected integration suite
passes 89 checks before adding the equilibrium module tests. Seventeen focused
equilibrium checks pass in both environments. The final combined selected
integration suite passes **106 tests in 50.27 s** in the Gazebo environment:
61 solver +16 predictor +10 hardware-mode +2 nonlinear scorer +17 equilibrium.
This overlaps earlier suites, is not additive and is not the full repo suite.
Afterward, the scorer tests gained an optional-OSQP skip guard and both were
rerun successfully; runtime code was unchanged. Exact final-integration sources
precede that test-only adjustment. Preserve the initial overly tight analytic test fixture,
surface-velocity slice error and NumPy-bool serialization error with their
sources/logs. Corrected setup errors do not count as successful physics tests.
The bare `python` alias was unavailable; protocol creation was repeated using
the repository interpreter before physics.

**Evidence:** [I-31 presentation and evidence index](docs/iterations/2026-11-25/mpc-equilibrium/README.md),
[local declared protocol](results/mpc_equilibrium_20261125/protocol.json),
[five-anchor report](results/mpc_equilibrium_20261125/audit/report.json),
[equilibrium audit source](scripts/audit-mpc-equilibrium.py), and
[best-found holds figure](results/mpc_equilibrium_20261125/audit/goal_holds.png).

### I-31 cross-engine follow-up — completed open-loop hold diagnostics

**Purpose/conditions.** Check whether failed holds are exclusive to the private
prediction model before attributing I-30 retreat to that model. Two separate
pose/input pairs from saved Y2 s are initialized in a diagnostic Gazebo/DART
process on the same 10° side-slope/.04 m mesh. Hold fixed bounded torques for
0.4 s, no tracking controller or observer. The private model receives exactly
the returned Gazebo initial pose/twist/input, including its bridge's 1 µs idle
reset step; estimated private plane stays frozen. No ongoing performance run
is reset and no true contacts enter a controller.

| Pose/input pair | Engine | XY drift at 0.2 s | Rotation at 0.2 s | XY drift at 0.4 s |
|---|---|---:|---:|---:|
| Analytic pose, fitted torques | Gazebo/DART | 1.069 mm | 0.437° | 4.938 mm |
| Same pair | Private MuJoCo | 1.046 mm | 0.430° | 8.054 mm |
| Independent nearby fit | Gazebo/DART | 0.986 mm | 0.501° | 8.125 mm |
| Same pair | Private MuJoCo | 0.996 mm | 0.506° | 8.120 mm |

**Outcome/limits.** Both fixed-input targets fail in Gazebo as well as the
private model, with loaded shell-A contact maintained. This is not a
private-model-only failure for those pairs, does not identify the root cause
of I-30 retreat and does not establish physical goal unreachability. The
analytic-pose prediction differs materially by 0.4 s, so full-horizon accuracy
is not established by the close 0.2 s results.

**Failures/counts.** Two startup assertion failures are retained: first raw
pose matching, then zero velocity were too strict for the documented reset
microstep. Matching the actual returned state corrects the fixture. Two
completed holds initially logged zero normal loads because an exact-name
lookup missed `shell_A_smooth`; source, kinematics and logging failure are
retained. Prefix aggregation/raw force capture was corrected and both short
holds repeated. Repeated kinematics match exactly. Total **four completed
Gazebo holds, two distinct pose/input pairs**, plus two failed startup attempts;
these are not new closed-loop MPC trajectories.

**Decision.** Retain I-30 as the comparison controller, with its unresolved goal
error. Verify a physically consistent goal-holding operating state before
terminal design; the bounded nearby search did not exhaust configurations.
Do not infer that particle filtering or further weight tuning fixes this result.

**Evidence:** [sealed Gazebo/private report](results/mpc_equilibrium_20261125/independent_search/gazebo_hold/report.json),
[matching/count/failure audit](results/mpc_equilibrium_20261125/independent_search/gazebo_hold/comparison_audit.json),
[0.1x hold diagnostic video](results/mpc_equilibrium_20261125/videos/nearby_goal_hold_gazebo_vs_private.mp4).
The 4.05 s clip reconstructs 81 saved poses at 20 fps using MuJoCo visuals;
Gazebo/DART supplies the left-panel dynamics. It explicitly labels open-loop
fixed torques/no feedback, does not rerun physics and is not a controller
performance comparison. Video source, decoded final-frame check and hashes
are retained. A new I-31 evidence pack is separate from immutable earlier packs.

## I-32 — Feedback-on recovery after the demonstrated drift

**Date/status:** 2026-11-25; user-authorized, protocol declared before new
physics; implemented, run and analyzed. No controller tuning or algorithm
replacement was performed in this campaign.

**Question/correction.** The user correctly observed that the I-31 clip never
showed a return, used a uniform slope rather than Mars terrain, and showed a
tilted platform. It was a 0.4 s fixed-input hold with feedback off. An unstable
balance point can require feedback; open-loop drift does not establish that
the controller cannot recover or that a different algorithm is needed. The
nonzero stationary acceleration residuals remain useful model/target evidence,
but are separate from a feedback recovery test. Tuning remains a possible
explanation; no causal conclusion is presumed.

**Declared comparison.** Reproduce the I-31 independent nearby fitted pose on
the same Gazebo/DART 10° side-slope mesh (.04 m grid), with original XY as the
fixed goal. For 0–0.4 s apply the same bounded fixed torques; run the existing
native observer/locator once each 5 ms using actual state/input history. At
0.4 s switch only the applied commands to either existing hardware-mode
gain-scheduled LQR/feedforward or existing I-30 trajectory MPC. Preserve state,
observer, estimator and synchronizer throughout. Observe another eight seconds.
No true contacts feed either controller. The ordinary design anchor remains
pi/2, and nominal joints are initialized once from the actual initial state.

**Acceptance/interpretation.** Show goal error and absolute world-up platform
tilt alongside its reference tilt and relative attitude error. A settled return
requires the final full second within 5 mm of the retained goal, XY speed
<=5 mm/s and reference attitude error <=2°, without a physical failure or input
bound violation. Also report first radius entry, minimum/peak/final error,
support history and fallback. A brief goal crossing is not a settled return.
The current reference intentionally leans on a slope; a horizontal platform is
not silently substituted as its objective. Neither failure nor success in
these two fixtures resolves all estimator/controller/tuning questions or
qualifies rough terrain. MPC still runs offline at its unchanged settings.

**Evidence:** [declared protocol](results/feedback_recovery_20261125/protocol.json).

### I-32 completed matched recovery — native succeeds, current MPC does not settle

The shared fixed-input history and feedback-switch state/observer match exactly.
Both simulations complete 8.4 s without a fall and with bounded physical inputs.
Both enter the 5 mm radius briefly at 0.435 s; their later behavior differs:

| Metric | Native LQR/feedforward | Current trajectory MPC |
|---|---:|---:|
| Goal error at feedback switch | 8.125 mm | 8.125 mm |
| Peak goal error during feedback | 32.788 mm | 88.278 mm |
| Final goal error | 0.381 mm | 31.215 mm |
| Final XY speed | 0.185 mm/s | 17.798 mm/s |
| Final-second maximum goal error | 0.381 mm | 49.518 mm |
| Final-second maximum XY speed | 0.518 mm/s | 19.423 mm/s |
| First complete one-second settling window starts | 4.67 s | None observed |
| Final absolute platform tilt | 9.732° | 9.739° |
| Final reference tilt | 9.731° | 9.731° |
| Final-second return gate | Pass | Fail |

The unchanged native controller recovers this demonstrated drift; the I-31
fixed-input hold therefore did not establish failure of feedback recovery.
The current MPC restores reference attitude but does not settle position in
the declared eight-second feedback window. It ends moving toward the goal,
so do not claim it can never return. Neither result guarantees indefinite or
rough-terrain stability. The platform's requested lean is not world-horizontal.

MPC has zero LQR fallback. There are 400 actuated accepted plans and 402 solved
QP calls, including three initial seeds; including the terminal observation,
401 plans/403 QP calls. A finite bounded nonlinear candidate can be selected
without proving global nonlinear optimality. Median planning takes about
0.997 s per .02 s simulated interval; this remains offline.

### I-32 longer original trajectories — extra time is not a uniform fix

After native recovery was observed, a separate protocol was declared before
extending the two original I-30 native trajectories from four to eight seconds
of post-motion recovery (total 9.4 s). All first 1,081 samples through 5.4 s
match the earlier baselines bit for bit across nine exact state/input/observer/
reference fields. The native controller/configuration source is unchanged.

| Original path | Goal error at 5.4 s | Goal error at 9.4 s | Final XY speed | Final-second gate |
|---|---:|---:|---:|---|
| Y | 98.826 mm | 5.804 mm | 1.721 mm/s | Fail |
| X | 5.300 mm | 139.607 mm | 298.623 mm/s | Fail |

Y benefits substantially from more time but still fails the declared final
one-second position/speed gate. X reaches about 1.01 mm at 7.12 s, then drifts
away later. Both physically complete without falling. No original-path MPC
extension is run here; these do not establish a matched longer-time trajectory
comparison with MPC.

The late X audit finds exactly zero motion, drive-speed and rolling-feedforward
references during 5.4–9.4 s. Error crosses 10 mm at 8.660 s; belt A first reaches
99% of its bound at 8.780 s, followed by true contact switching at 8.785 s.
At 8.885 s, truth and estimate both select belt A; LQR requests about
0.853 m/s, clipped to 0.3 m/s. Later shell-supported intervals also receive
synchronizer commands. Before 8.5 s patch identities agree and contact-point
gap stays below about 18.7 µm; later there are 21 identity-mismatch samples and
substantial belt saturation. Observer-versus-instantaneous-force differences
include filtering/timing effects. Correlation does not separate gain,
synchronizer, actuation, support-transition and estimator causes; no ablation
or tuning fix is claimed.

**Counts/verification.** Four new Gazebo executions: two held-drift feedback
cases and two extended original-baseline cases, totaling 7,124 guarded
controller calls. They are distinct fixtures; reused earlier baselines are not
added as new runs. Three focused recovery-metric tests pass. The earlier
106-test integration record is not rerun or added to this count. CLI help and
compile checks pass. Production controller/estimator code and parameters are
unchanged. Exact launch sources, test sources and raw results are preserved.

**Decision/evidence.** Keep native LQR/feedforward as the working baseline and
do not promote the current MPC. A successful local recovery and a late original
trajectory failure must both remain visible. The next native investigation
should target the repeatable late X event rather than accepting a short
near-goal frame or assuming extra time always resolves it.
[Presentation record](docs/iterations/2026-11-25/feedback-recovery/README.md),
[matched report](results/feedback_recovery_20261125/analysis/report.json),
[extended baselines](results/feedback_recovery_20261125/extended_original_baselines/analysis.json),
[late X audit](results/feedback_recovery_20261125/extended_original_baselines/late_x_audit/report.json),
[native recovery video](results/feedback_recovery_20261125/videos/native_feedback_recovery.mp4),
[matched LQR/MPC video](results/feedback_recovery_20261125/videos/feedback_recovery_native_vs_mpc.mp4).
Both clips reconstruct saved Gazebo physics at 0.5x with the feedback switch,
goal error and absolute/reference tilt explicitly labeled; rendering adds no
physics. Earlier presentation packs remain immutable.

## I-33 — Frozen-model and planning checks narrow the MPC issue

**Date/status:** 2026-11-25; implemented/analyzed offline follow-up to I-32.
Protocols and source were saved before each calculation. No additional Gazebo
executions, controller changes, weight tuning or estimator replacement.

**Question/change.** Distinguish unexpected prediction error from the intent
and quality of the selected MPC plans. Reconstruct the six estimated planes at
0.4, 0.6, 1, 2, 4 and 7 s, verifying saved states and offsets, and replay actual
future inputs at 20 ms stages. Each stage's command agrees across its four
5 ms measured samples. Compare saved Gazebo motion at 20/100/400 ms:

| Horizon | Median XY mismatch | Maximum XY mismatch | Maximum rotation mismatch |
|---|---:|---:|---:|
| 20 ms | 0.00261 mm | 0.00292 mm | 0.000758° |
| 100 ms | 0.01272 mm | 0.06491 mm | 0.01743° |
| 400 ms | 0.11547 mm | 1.45397 mm | 0.63864° |

Selected optimized forecasts themselves retreat: initial 0.4 s plan predicts
8.125 to 117.973 mm goal distance, the 2 s plan 44.903 to 58.604 mm and the 4 s
plan 87.407 to 88.098 mm. At 7 s the forecast approaches. These checks do not
validate Jacobians, prove a sole failure cause, or guarantee tuning success;
they do not support assigning the failed recovery solely to unexpected drift.

**A discriminating cost check.** At the initial 0.4 s anchor, reconstruct the
same model, target, weights, bounds, previous input and nonlinear scorer. The
selected plan's cost and every predicted state reproduce exactly. Evaluate two
bounded 20 ms command sequences obtained from the saved future native run:

| Offline sequence | Nonlinear cost | Predicted terminal goal error | Predicted absolute tilt |
|---|---:|---:|---:|
| Saved selected MPC | 24,525.748 | 117.973 mm | 54.317° |
| First native 5 ms command per stage | 41,777.448 | 133.215 mm | 53.488° |
| Mean of four native 5 ms commands per stage | 125.012 | 21.723 mm | 10.282° |

The averaged sequence costs about 196 times less under the unchanged objective
and obeys the same bounds. Thus the one-SQP search missed a feasible candidate
at this anchor; it is premature to conclude the weights require the observed
retreat. Simple first-sample downsampling is poor, so not every native-derived
seed helps. Saved future commands are diagnostic hindsight, not a deployable
policy, a new controller or evidence of a successful online fix.

**Decision/limits.** If MPC research continues, investigate feasible
initialization/nonlinear-search quality before further cost changes or a new
estimator. This counterexample does not prove a practical seed will fix the
closed-loop recovery. Keep native LQR as the comparison baseline and separately
diagnose its late contact-transition failure. Six replay anchors and three
offline candidate evaluations reuse I-32 traces; they are not additional Gazebo
cases. No model/controller source is changed. A JSON-label clarification is
preserved separately from calculations; exact cost equality is checked.

**Evidence:** [replay protocol](results/feedback_recovery_20261125/model_replay_protocol.json),
[replay report](results/feedback_recovery_20261125/model_replay/report.json),
[candidate protocol](results/feedback_recovery_20261125/candidate_cost_protocol.json),
[candidate report](results/feedback_recovery_20261125/candidate_cost/report.json), and
[presentation index](docs/iterations/2026-11-25/feedback-recovery/README.md).

## I-34 — Proposed priority: diagnose why the MPC search drifts

**Date/status:** 2026-11-25; proposed after the user's I-32/I-33 review. No new
controller, seed, solver change, tuning experiment or simulation in this entry.
Earlier evidence/presentation packs remain frozen.

**Direction/evidence.** Prioritize the MPC drift diagnosis; keep LQR as a
benchmark and the late native X event as a regression case. Current MPC makes
one SQP refinement per seed, initially from held previous input/small shaft
pulses and later from the shifted prior plan. Solving that local QP does not
establish nonlinear optimality. I-33's bounded candidate with 196 times lower
cost under the unchanged objective makes search/initialization a concrete first
target. Accurate actual-input replay does not validate the Jacobians. Saved
future LQR commands remain an offline counterexample, not an online seed.

**Proposed next experiment.** Freeze the failed 0.4 s and 2 s states. Keep model,
weights, horizon and bounds fixed. Compare one/two/five refinements and a
practical LQR-feedback rollout seed using estimated state/private predictions;
retain that feasible rollout as a candidate cost benchmark. If refinement does
not reduce actual nonlinear cost as expected, check directional derivatives and
sparse/full Jacobians before changing weights. Then repeat matched closed-loop
recovery. Include a 20 ms held-LQR comparison: current native feedback is 5 ms
while MPC holds inputs for 20 ms. Preserve the original 5 ms LQR result.

**Decision rule/limits.** Measure nonlinear cost reduction, settling, excursion,
attitude, bounds, fallback and runtime; record failed trials. No guaranteed
superiority or deployable fix. Cost/terminal/horizon tuning follows diagnosis
of the search contribution; no estimator replacement is justified by the
counterexample alone.

**Evidence/context:** [candidate counterexample](results/feedback_recovery_20261125/candidate_cost/report.json),
[one-refinement implementation](scripts/run-mpc-comparison.py),
[MIT trajectory-optimization notes](https://underactuated.mit.edu/trajopt.html),
[linear MPC/LQR terminal-design example](https://www.mathworks.com/help/mpc/ug/using-terminal-penalty-to-provide-lqr-performance.html).
References supply design context, not guarantees for this nonsmooth robot.

### I-34 authorized follow-up — implementation and experiments completed

**Status/change.** The user authorized the proposed investigation and asked
whether MPC uses observer contacts and can predict future contact. Implemented
an optional practical native-feedback rollout seed, configurable refinement
budgets and a held-native cadence control. Model, costs, .4 s horizon, physical
bounds and contact estimator remain unchanged. Old defaults retain one
refinement with the new seed disabled. Exact pre-change, test and launch
sources are preserved; the original/default-new runtime output and full input
sequence at 0.4 s match bit for bit.

**Present contact versus future prediction.** Hardware-mode momentum observation
estimates net wrench; the locator infers point/patch/loads; filtered normal and
friction plus equivalent point/total load condition MPC's private plane. No
live Gazebo contacts enter control. Future private contacts are computed by
geometry/dynamics, not fixed to the observed patch label. The old first plan
already predicts wheel support loss at +298 ms and fork-arm ground contact at
+373 ms; saved predicted states reproduce exactly. At 2 s it predicts shell-A
support throughout. These are hypotheses under candidate inputs, not actual
falls after replanning. The single plane/friction stays fixed over .4 s;
unknown upcoming terrain or a general multi-surface/contact posterior is not
predicted. Native feedforward fields are shadows when MPC supplies direct
inputs. Contact prediction is present; quality of using it is a separate issue.

**Practical seed.** Clone current contact-free controller/mirror, observer,
locator/filter/synchronizer history and nominal joints. Simulate native policy
at 5 ms in private predicted states, mean each four inputs into a 20 ms
sequence, then independently replay/score the coarse inputs. The first already-
computed native command is passed explicitly to avoid duplicate observer
updates. Explicit original-function calls bypass the experiment's monkeypatch.
No saved future command/state or true terrain/contact is read; source state
is unchanged. Only hardware/least-squares mode is supported by this helper.

**Authoritative actual-runtime frozen matrix:**

| At 0.4 s | One refinement | Two | Five |
|---|---:|---:|---:|
| Original bank | 24,525.748 | 12,610.934 | 5,599.801 |
| Add predicted-native seed | 129.089 | 127.556 | 99.880 |

At 2 s, all variants are approximately 58.338715. The initial seed is useful
without new weights, but five refinements at one frozen anchor are not a
closed-loop result. The additional two-refinement live gate (>=10% improvement
at both anchors) fails: about 1.19% initially, negligible at 2 s. It is not run.
The primary one-refinement seeded case isolates initialization at the live level.

**Preserved diagnostic stages/failure.** Initial independent per-seed chains
and later global-best continuations differ in cache/refinement ordering from
the final runtime-entrypoint matrix; all are labeled and preserved. A too-strict
cold-QP comparison at 2 s fails on cost difference 4.96e-5 (~8.5e-7 relative)
against the old continuously warmed solver. Saved-plan replay cost/states remain
exact; the fresh solve is not relabeled bit-identical to old cache history.

**Derivative finding.** At the audited initial seeded plan, sparse interpolation
predicts directional cost derivative about -57.20 versus nonlinear -18.26.
Full-stage evaluation predicts -57.57456 versus -57.57461 and accepts cost
129.089 to 120.636; sparse tested line steps worsen cost in that separate audit.
At 2 s full-stage directional agreement is also close but cost improvement is
tiny. Directions differ between models; no universal Jacobian validation or
sole-cause proof. Full Jacobians are not adopted in a live controller here.

**Closed-loop result: initialization alone does not fix drift.**

| Case | Input update | Final goal error | Peak feedback error | Final XY speed | Final-second gate |
|---|---:|---:|---:|---:|---|
| Native LQR, reused I-32 | 5 ms | 0.381 mm | 32.788 mm | 0.185 mm/s | Pass |
| Unchanged native held longer, new | 20 ms | 49.026 mm | 83.109 mm | 9.213 mm/s | Fail |
| Original MPC, reused I-32 | 20 ms | 31.215 mm | 88.278 mm | 17.798 mm/s | Fail |
| Practical-seeded MPC, new | 20 ms | 28.982 mm | 88.643 mm | 18.224 mm/s | Fail |

All shared drift prefixes and switch state/observer match exactly. Both new
cases complete without falling and keep applied inputs bounded. The slower
native case holds unchanged 5 ms-designed gains; it is not a redesigned 50 Hz
LQR and does not establish the best achievable slower-native performance.
Seeding improves initial modeled cost but gives no settled return and no peak-
excursion improvement in the matched live case. Do not promote it as a fix.
Platform lean remains near its ~9.73° reference, not world-horizontal.

Seeded MPC has zero seed-generation failures and zero true native fallback.
It selects lower modeled cost than its native-policy candidate in all 401
plans. The 400 actuated accepted plans use 802 solved QP calls (401/804 including
the terminal observation); all 1,600 actuated feedback samples are SQP-refined
source-3 commands, not source-4-only proposals or native fallback. Median
planning time is about 2.02 s per .02 s simulated interval, still offline.

**Why a low local cost can still drift.** A read-only decomposition of saved
costs reconstructs totals exactly. At 2 s the selected plan costs 58.339 and
predicts 58.604 mm terminal distance; the practical native candidate costs
109.299 and predicts less retreat, 51.803 mm. Its XY-position cost improves
only 52.265 to 49.476 within .4 s, while tilt cost rises 0.829 to 44.486 and
angular-velocity cost 0.284 to 8.124. Input-effort costs are only 0.046/0.049.
This is a concrete short-window balance/tracking tradeoff, not proof that a
specific weight or horizon change will solve the closed-loop case. Neither
candidate reaches the goal within that horizon.

**Counts/verification/decision.** Two new Gazebo executions, 3,362 guarded calls;
two I-32 baselines are explicitly reused. Frozen-state optimizer calls, contact
replays and cost decomposition are private diagnostics, not additional Gazebo
cases. The selected integration suite passes 124 checks in 46.34 s. The 15 seed
checks also pass separately in both environments; counts overlap and are not
added. Clone isolation, bounds, timing, recursion bypass and forbidden-contact
reads are tested. Earlier packs remain immutable. No defaults, observer or
particle filter are replaced. Better initialization alone is rejected as the
settling fix. Next isolate horizon/terminal return value and attitude-tracking
priorities with derivative fidelity/cadence controlled; do not infer that MPC
lacks contact information or that a new estimator is needed.

**Evidence:** [I-34 presentation/evidence index](docs/iterations/2026-11-25/mpc-search/README.md),
[protocol](results/mpc_search_20261125/protocol.json),
[frozen runtime matrix](results/mpc_search_20261125/frozen_search/runtime_entrypoints/report.json),
[derivative audit](results/mpc_search_20261125/frozen_search/derivative_audit/report.json),
[contact audit](results/mpc_search_20261125/contact_prediction/summary.json),
[live comparison](results/mpc_search_20261125/analysis/report.json),
[saved cost breakdown](results/mpc_search_20261125/cost_breakdown/report.json), and
[comparison video](results/mpc_search_20261125/videos/mpc_original_vs_predicted_native_seed.mp4).
The clip reconstructs saved Gazebo physics; it is not a private-model-versus-
Gazebo comparison and adds no physics.

## I-35 — Longer-horizon frozen comparison

**Date/status:** 2026-11-25; authorized, run and analyzed. Six private MuJoCo
forecasts; zero new Gazebo trials. Neither longer horizon passes the declared
selection rules. No default, observer, weight or core controller change.

**Question/change.** Does .4 s lookahead miss the future benefit of corrective
lean and return? At the same I-32 failed-MPC states (.4 s and 2 s), compare
.4/.8/1.2 s horizons (20/40/60 stages), full-stage Jacobians, present-state
predicted-native seed and a fixed five-refinement budget. Keep weights/scales,
input/change costs, terminal multiplier 4, bounds, model, observer/locator,
friction, solver tolerances and .02 s command/stage period fixed. The terminal
penalty moves to each new horizon end. Extend the 2 s preceding warm sequence
with its last bounded input before the normal runtime shift. No saved future
commands seed this experiment. Pre-change and exact tested sources are frozen.

**Conditions/gates.** Reuse the I-32 slope fixture and observer histories;
private predictions use the observer-conditioned single local plane, not a Mars
forecast or real measurements. Exact simulation state remains an assumed
measurement. Before calculation, declare selection of the shortest longer
horizon passing both anchors. Require bounded inputs, wheel load >=5% weight,
no nonwheel load >.05 N and absolute tilt <=20° at 1 ms physics substeps. Allow
early overshoot but cap peak distance at 40 mm plus same-horizon native-relative
criteria. At 2 s require terminal distance <=90% initial, a closing final .2 s,
peak <=75 mm, genuine nonlinear improvement and changed first input. Compare
costs only within a horizon. If none passes, do not launch Gazebo.

| Saved state | Initial distance | H=.4 final | H=.8 final | H=1.2 final |
|---|---:|---:|---:|---:|
| .4 s | 8.125 mm | 13.954 mm | 43.951 mm | 81.028 mm |
| 2 s | 44.903 mm | 58.603 mm | 71.860 mm | 107.228 mm |

**Outcome/failures.** H=.8 retains wheel support but fails the early excursion
and later return/closing gates; its late terminal radial velocity is outward
301.51 mm/s. H=1.2 predicts 83.58°/98.98° peak tilt, wheel support loss and
loaded nonwheel contact. No new actual Gazebo fall is observed: these are
private-model predictions. All 42 QP calls solve and pass the existing normalized
KKT check, with zero seed-generation/execution failures; that is not nonlinear
convergence or motion-gate success. The early H=1.2 case retains the native
candidate with no nonlinear improvement. Raw costs across horizons are not
ranked. Plan wall times 14–65 s include concurrent-worker contention and remain
far above the .02 s simulated command period.

**Limitations/learning.** The fine 5 ms native-policy trajectory and its
independently replayed averaged 20 ms inputs diverge by 77–103 mm terminal XY
at longer horizons (3.77–5.25 mm at .4 s). Coarse inputs are correctly replayed
and scored; this shows a seed-quality limitation, not fine states mistakenly
used as coarse dynamics. Some long-horizon Hessian maxima reach 10^17–10^25;
relative negative eigenvalues at that scale do not prove physical nonconvexity.
No objective scaling or PSD repair is applied. Five refinements and solved local
QPs do not certify the best nonlinear plan. Per-refinement costs/solver records
are saved; intermediate accepted motion is unavailable and no duplicate solves
are run to add it. Every common state/target/native-input prefix and every
1 ms replay's 20 ms endpoints match bit for bit.

**Decision/next hypothesis.** Do not launch the conditional Gazebo test or
promote a horizon change. This implementation did not find a credible return;
it does not establish physical impossibility or that longer horizons cannot
help. Next proposal: construct each native seed stage from the state actually
reached under its held 20 ms input, with consistent cloned observer/controller
history, then compare seeds at fixed horizon/cadence/weights. This is not
implemented here. Numerical conditioning remains a separate unresolved issue.
No particle-filter or estimator replacement is justified by this result.

**Verification/evidence.** New diagnostic CLI/compile checks and six completed
forecasts; no new unit-test suite or Gazebo executions. Prior I-34's 124 selected
checks are not added to these counts. Exact worker hashes, all shared prefixes,
bit-exact replay endpoints, compact copies and archive contents are verified.
Unexecuted later instrumentation is labeled separately; the repo script equals
the tested worker source. Earlier presentation packs remain immutable.
[Presentation/evidence index](docs/iterations/2026-11-25/mpc-horizon/README.md),
[protocol](results/mpc_horizon_20261125/protocol.json),
[report/gates](results/mpc_horizon_20261125/frozen/report.json),
[trajectory plot](results/mpc_horizon_20261125/frozen/horizon_trajectories.png),
[QP conditioning](results/mpc_horizon_20261125/frozen/solver_conditioning.csv).

## I-36 — Proposed priority review after the negative horizon result

**Date/status:** 2026-11-25; recommendation in response to the user's doubt
about continuing this direction. Proposed only: no code, new calculations,
simulation, tuning or algorithm change. This does not overwrite I-35 or its
frozen presentation pack, and no follow-up experiment is represented as
user-approved or completed.

**Evidence/reassessment.** I-34's practical seed markedly lowers initial modeled
cost without settling the matched live recovery; I-35's longer horizons do not
produce qualifying return plans. Making the seed consistent with 20 ms held
inputs is a valid implementation hypothesis, but its large fine/coarse gap
does not establish that another seed fix is the highest-value next robot
improvement. The existing 5 ms native LQR/feedforward recovers one matched drift
case; holding its unchanged commands at 20 ms fails. This establishes cadence
sensitivity for that controller, not that 20 ms control is impossible or the
sole cause of MPC drift. At the later short-horizon anchor, the modeled objective
also penalizes corrective lean enough to prefer more position retreat among
the compared candidates. Search quality, cost preference and update timing
remain distinct limitations.

**Recommendation/next hypothesis.** Deprioritize direct-actuation MPC tuning as
the next practical improvement; retain it as research evidence. Use the
unchanged 5 ms native controller and observer as the working baseline and
investigate the actual late X recovery failure already recorded in I-32.
That path reaches about 1.01 mm error at 7.12 s, then exceeds 10 mm at 8.660 s;
belt saturation starts at 8.780 s and true contact switching at 8.785 s. Since
drift precedes those later events, neither is established as its initial cause.
First inspect the saved pre-onset state, reference-relative lean/rate, changing
configuration, separate LQR/feedforward/synchronizer commands, observer support
and applied inputs. Then choose one targeted matched ablation from the earliest
supported explanation, retaining the full preceding history. Do not repeat the
already-regressing I-17–I-21 reference/allocation changes without new evidence.

**Limits/decision boundary.** No broad robustness claim for LQR, no disproof of
MPC, no new particle-filter justification, and no claim that the observer is
universally correct. Judge any next candidate by the same original goal,
settling, attitude, command bounds and retained regression cases, rather than
modeled objective reduction alone. This recommendation changes the proposed
priority; the diagnostic/ablation itself has not run.

**Evidence:** [I-32 recovery and late-event record](docs/iterations/2026-11-25/feedback-recovery/README.md),
[I-34 search record](docs/iterations/2026-11-25/mpc-search/README.md),
[I-35 horizon record](docs/iterations/2026-11-25/mpc-horizon/README.md), and
[sample-time/horizon design context](https://www.mathworks.com/help/mpc/ug/choosing-sample-time-and-horizons.html).
External design guidance is context, not a diagnosis of this robot.

## I-37 — The video shows sustained return: correct the priority inference

**Date/status:** 2026-11-25; completed saved-data review prompted by the user's
I-34 video observation. No new physics, controller change or test execution.

**Question/evidence.** Is MPC slowly going back toward the goal in that video?
Yes. Hash-verified precision traces show original MPC peaking at 88.278 mm
(4.360 s), then decreasing monotonically to 31.215 mm at 8.4 s. Seeded MPC peaks
at 88.643 mm (4.295 s), then decreases monotonically to 28.982 mm. In the final
second their errors drop 49.518→31.215 mm and 47.939→28.982 mm. Every final-window
radial sample points inward; final radial velocities are −17.174/−17.989 mm/s.
These are recorded Gazebo trajectories, distinct from I-35 private forecasts.

**Correction/limits.** Both fail the declared settled-return criterion within
eight seconds of feedback, but show sustained return when the recording stops.
That deadline does not establish inability to recover. I-36's proposed pivot
gave that failure too much weight; its next-priority recommendation is qualified
by this review. No guarantee of eventual settling, no claim that the observed
improvement fixes overshoot, runtime or broad robustness. Native late-X failures
and I-35 rejected forecasts remain intact, rather than being overwritten.

**Revised proposal.** Before rejecting the seeded MPC on recovery grounds,
extend that unchanged I-34 live case to 16.4 s total (16 s feedback). Keep its
one refinement, stride-5 Jacobian, .4 s horizon, observer, weights, bounds,
reference and 20 ms command timing; do not substitute I-35 settings. Preserve
the exact prior sources and verify the common .0–8.4 s prefix. Retain the same
one-second settling gate and report overshoot, oscillation or renewed drift.
Prior baselines are reused, not new executions. This extension is proposed
only and has not been launched.

**Verification/evidence.** Independent read-only review agrees with the inward
trend and verifies both input hashes. A saved-data reduction reproduces the
table and plot; compact copies retain the exact audit source and hashes.
I-32/I-33 and I-34 presentation archives retain their original hashes. No
overlapping unit-test counts are added.
[Review and plot](docs/iterations/2026-11-25/mpc-return-review/README.md),
[raw audit](results/mpc_return_review_20261125/report.json),
[original video](results/mpc_search_20261125/videos/mpc_original_vs_predicted_native_seed.mp4).

## I-38 — Authorized unchanged MPC extension to test eventual settling

**Date/status:** 2026-11-25; declared and launched; completed follow-up below. The user
authorized I-37's proposed extension. One new Gazebo/DART run: .4 s matched
fixed-input drift then 16 s seeded MPC feedback (16.4 s total). Earlier
I-32/I-34 traces are reused baselines, not new executions.

**Question/change.** Does the observed inward return finish and settle with
more time? Only requested duration/output change. Retain exact I-34 seeded
sources/settings: one refinement, stride-5 Jacobian, .4 s horizon, .02 s input
hold, .005 s observation, observer/locator, weights, model, bounds, starting
pose, retained XY goal and slope-lean reference. Uniform10° slope mesh .04 m,
not Mars. No resets at feedback switch or old end; no controller/default change.

**Preflight/protocol.** All 52 source hashes, saved-case and gain-cache hashes,
and NumPy/SciPy/MuJoCo/OSQP versions match I-34. The unchanged runner snapshots
sources before execution. Verify 1,681 physical/observer/reference/input
samples and 401 plan decisions through8.4 s, excluding timing metadata. The
old terminal command becomes actuated only in the extension. Keep the original
final-full-second gate (<=5 mm, <=5 mm/s, <=2° reference-relative lean),
completion/no fall and bounded inputs. Record crossings/overshoot, first settled
window, late drift/fallback and runtime. No outcome is claimed while running.

**Evidence:** [running presentation record](docs/iterations/2026-11-25/mpc-extended-return/README.md),
[declared protocol](results/mpc_extended_return_20261125/protocol.json),
[launch command](results/mpc_extended_return_20261125/launch_command.txt),
[live log](results/mpc_extended_return_20261125/launch.log).

### I-38 completed — near-goal return, renewed retreat, no settled hold

**Outcome.** One new 16.4 s Gazebo/DART run completes without a fall. The old
1,681 samples through 8.4 s match bit for bit across every non-wall precision
and rollout field; all 401 plans match after excluding wall timings. Source,
settings, packages, terrain bytes, gain cache, initialization and activation
also match. This is a verified continuation of the recorded history with no
new estimator, gain, cost, seed algorithm or horizon setting.

| Event | Time | Goal distance |
|---|---:|---:|
| Old cutoff, moving inward | 8.400 s | 28.982 mm |
| Reenters 5 mm radius | 10.185 s | <=5 mm |
| Closest added-interval approach | 10.755 s | 2.936 mm |
| Last sample in this 5 mm visit | 11.400 s | <=5 mm |
| Largest subsequent retreat | 15.165 s | 20.492 mm |
| Final endpoint, moving inward again | 16.400 s | 19.100 mm |

**Acceptance/interpretation.** Position is near goal for 1.215 s, but speed
exceeds 5 mm/s during part of that visit. All position/speed/reference-lean
conditions hold together for at most .530 s; no full 1 s settled window occurs.
Final XY speed is 2.997 mm/s, inward radial speed 2.052 mm/s, absolute tilt 9.754°,
reference 9.731°, and relative lean error .0262°. Final 1 s max error 20.434 mm
exceeds 5 mm, so the unchanged final gate fails. The user's observed return
was real, and the extension establishes a later near-goal passage followed by
renewed separation and another inward trend. It does not establish eventual
convergence/divergence, a limit cycle, or a particular damping/gain/cost cause.

**Contact/commands.** In all 1,600 added-interval samples, truth and estimate
identify dominant shell A, with zero patch transitions/disagreements. Minimum
logged normal load 17.947 N, zero logged fork load, and no added-interval input
saturation. Actual inputs remain bounded throughout. This event is not
accompanied by a patch handover or command saturation; dominant identity alone
does not validate every contact estimate or general multi-contact inference.

**Counts/verification.** 3,281 guarded calls; 800 actuated accepted plans and
1,602 solved QPs (801/1,604 including terminal observation). All 3,200 actuated
feedback samples use SQP-refined source 3; zero true native fallback or
seed-generation/trial failures. Median actuated update 2.441 s per .02 s simulated
interval, still offline. One new simulation, not a new unit-test suite; prior
124 checks are not added. Independent review checks prefix/gate arithmetic.
Pre-execution tooling review corrected exclusion of wall-clock plane_update_s
from plan equality before analysis; physical times remain included. Primary
analysis is sealed before a separate saved-data event-detail stage; no extra
physics or duplicate optimization fills that stage.

**Media/preservation/decision.** The 32.85 s half-speed video shows the fixed
goal inset, old 8.4 s cutoff, error/speed/absolute/reference-tilt charts, and final
gate. It reconstructs saved Gazebo states in MuJoCo, adds no physics, and its
decoded final frame/hashes are verified. Exact launch, analysis and render
source stages plus compact reports are retained outside ignored results;
larger NPZ/video payloads are in a separate presentation bundle. Earlier packs
remain immutable. Keep this controller as an experimental reference: it can
return near the goal in this fixture but has not held it by 16.4 s. The more
concrete next diagnostic is the near-goal 10.2–11.4 s command/prediction response;
no new tuning, estimator replacement or further extension is performed here.

**Evidence:** [completed presentation record](docs/iterations/2026-11-25/mpc-extended-return/README.md),
[report](results/mpc_extended_return_20261125/analysis/report.json),
[return events](results/mpc_extended_return_20261125/analysis/return_events.json),
[prefix verification](results/mpc_extended_return_20261125/analysis/prefix_verification.json),
[full video](results/mpc_extended_return_20261125/videos/seeded_mpc_extended_return.mp4), and
[presentation bundle](results/mpc_extended_return_20261125/presentation-pack.zip).

## I-39 — Keep fast LQR; separate contact prediction from iLQR

**Date/status:** 2026-11-25; architecture review and proposed next experiment.
The user prefers LQR for now and asks about iLQR, predictive contacts and a
better development direction. No optimizer, controller mode, gain, observer,
configuration or source is changed; no simulation or numerical test runs.
Completed I-38 artifacts and presentation archives remain frozen.

**Clarification.** The working baseline is gain-scheduled LQR with contact-aware
feedforward and incoming-drive synchronization, using 5 ms feedback in the
retained Gazebo comparisons. iLQR iteratively rolls out a nonlinear model and
solves local time-varying LQR problems along a nominal trajectory. It is an
optimization method, not a contact estimator; used in a receding-horizon loop
it can be a nonlinear MPC solver. The existing SQP prototype already makes
trajectory linearizations and quadratic subproblems, so changing to iLQR does
not newly supply contact prediction or establish better settling. Riccati
structure may help computation, but model/derivative costs and measured runtime
still require validation. Input limits need an appropriate constrained method;
hard contact transitions require suitable derivatives/hybrid treatment or a
validated smooth contact model. Neither issue disappears with the algorithm's
name.

**Present versus future contact.** Current observation remains the anchor:
momentum wrench -> support locator -> filtered normal/friction/load estimates.
EstimatedPlanePredictor already predicts future unilateral/frictional contacts
from state, geometry and candidate actions on that fitted local plane. The
plane/friction are frozen over each prediction, not the robot's future patch
identity. Multiple robot contacts with that plane can appear in the model;
arbitrary unseen terrain planes and general contact-distribution uncertainty
are not inferred. The LQR's existing ContactSynchronizer has a .12 s
constant-velocity kinematic preview, explicitly distinct from dynamic contact
prediction. Future measurements must correct predictions; a predicted contact
must not be treated as an observed contact.

**Recommendation.** Retain the observer-driven 5 ms native LQR/FF as the live
baseline. First evaluate a short dynamic preview under that same fast feedback
policy in diagnostic/shadow mode. Reuse private predictor and controller-clone
components, retaining fine 5 ms actions/states instead of averaging them into
20 ms holds. Actual comparison trajectories must also use native LQR, with
matching goals, full observer/controller history and commands. Do not compare
a native-policy forecast against an actual MPC future and call the difference
model error. Start with one single-support case and one controlled shell/belt
transfer, using the existing late native-X event as a diagnostic anchor where
history can be reconstructed correctly. Score contact identity, timing,
location/effective lever arm, load transfer and motion against simulator truth
offline; truth remains excluded from control. These tests are proposed only.

**Decision boundary.** Forecast accuracy/runtime must be measured before using
it to change gain blending, feedforward or existing incoming-drive preparation.
Do not assume better preview fixes the original failure. I-38's renewed drift
occurred with matching shell-A identities and no handover/saturation; that
does not validate every estimate, but gives no evidence for replacing the
observer to fix that event. Prior I-17–I-21 allocation/reference regressions
remain counterexamples to repeating a broad feasibility/tilt-weight sweep.

If a planner is later justified, a slower layer can choose bounded motion/lean
references while fast LQR continues stabilizing. Its predictor must include
the fast LQR/observer loop within each planning stage, rather than replace it
with held direct torques. iLQR could be tested offline on a controlled nominal
trajectory, with input bounds and feedback-cadence comparisons, before hybrid
contact planning. Re-linearizing at an arbitrary non-equilibrium state alone
does not supply a dynamically consistent reference or stability certificate.
No online timing feasibility or hardware readiness is claimed.

**Evidence and design context:**
[native feedback](src/spherical_wheel/offroad_control.py),
[existing kinematic preview](src/spherical_wheel/synchronization.py),
[private dynamic predictor](src/spherical_wheel/predictive_model.py),
[fine policy rollout components](src/spherical_wheel/predictive_seed.py),
[I-38 observed return/retreat](docs/iterations/2026-11-25/mpc-extended-return/README.md),
[MIT trajectory optimization/iLQR notes](https://underactuated.mit.edu/trajopt.html),
[Control-Limited DDP](https://roboti.us/lab/papers/TassaICRA14.pdf),
[hybrid iLQR](https://arxiv.org/abs/2103.14584), and
[hybrid iLQR in MPC](https://arxiv.org/abs/2207.04591).
Primary references describe algorithms, not demonstrated improvements on this
wheel. Repository evidence was reviewed read-only; documentation links and
unchanged source/archive hashes are checked without rerunning physics.

## I-40 — Authorized LQR contact forecast and trajectory audit

**Date/status:** 2026-11-25; declared, implementation/validation in progress.
The user authorized I-39's diagnostic forecast experiment and requested more
tests/trajectories. Eight fresh native Gazebo/DART cases are declared before
campaign calculations. No result or controller improvement is claimed yet.

**Question/change.** Keep hardware-mode native LQR/FF/synchronization running
at 5 ms with existing gains, least-squares allocation and observer/locator.
Add a separate diagnostic that clones its current history and forecasts
200 ms at the same 5 ms feedback cadence, scoring 50/100/200 ms endpoints.
No 20 ms averaging, optimizer replacement, future-command replay as a seed,
or true-contact input. Reuse private estimated-plane prediction, with its
plane/friction frozen within each rollout and cloned filters updated from
predicted states. Preserve fit failures/flags rather than repairing from truth.

**Cases/protocol.** Flat hold/x/y-transfer, slope-x late regression/slope-y,
flat out-and-back/triangle and actual Mars figure-eight phase+.9. Standard
terrain-informed startup placement is declared, exact simulated state remains
an assumed measurement, and live contact reads are guarded. The late slope
paths retain their .8 s measured-origin reanchor; forecasting starts after .9 s
so the future origin reset is not leaked into a past forecast. Other anchors
start at .4 s. Up to12 uniform primary anchors plus8 separately labeled
truth-selected pre-transfer anchors per case, with unique-event counts and
censored endpoints. The actual future uses the same native policy/path.

**Comparison/decision.** Compare contact sets/identity/timing, load shares,
loaded points/effective lever and motion, retaining raw and15ms-dwell events.
Observer-persistence and constant-velocity motion/geometry are explicit
diagnostic baselines; the existing120ms preparation preview is an exposure
warning, not a force model. Score only common observables fairly. A named
transfer fixture does not guarantee an isolated transfer; that criterion must
be checked. Report trajectory completion, tracking and original settling/Mars
gates separately. This is diagnostic-only with no automatic command adoption.
Source/test/failure stages, exact fresh-run provenance and earlier archives
are preserved; counts distinguish unit tests, actual runs and private forecasts.

**Evidence:** [presentation record](docs/iterations/2026-11-25/lqr-contact-forecast/README.md),
[protocol](results/lqr_contact_forecast_20261125/protocol.json),
[exact cases](results/lqr_contact_forecast_20261125/campaign/jobs.json).

### I-40 completed — useful motion forecasts, contact preview remains diagnostic

**Implementation/validation.** Added diagnostic-only
`contact_prediction.forecast_native_contacts`, retaining 5 ms native commands,
states, private patch loads/points and current kinematic preview. The current
observer/controller history is cloned; solved private contacts never feed
that policy. Existing controller/model/seed files remain unchanged. Latest
45 selected checks pass in both .venv and the Gazebo environment: 14 new
forecast, 15 seed and 16 model checks. Stage/environment counts overlap, are
not additive and are not a full-repo suite. A pre-campaign review corrected
stale preview timing in the API's before-command branch; exact earlier and
later passing source stages remain preserved.

**Actual trajectory results.** Eight fresh Gazebo/DART runs complete without
falls, with 18,848 guarded calls and finite bounded applied commands. Four of
seven controlled cases pass the original final-second settling gate; the Mars
case fails its separate existing route gates. No forecast changes actuation.

| Case | Final original-path error | Quality gate |
|---|---:|---|
| Flat hold | .0001 mm | Pass |
| Flat x | 1.77 mm | Pass |
| Flat y transfer fixture | 10.18 mm | Fail |
| Slope x late regression | 99.45 mm | Fail |
| Slope y | 6.02 mm | Fail |
| Flat out-and-back | 3.21 mm | Pass |
| Flat triangle | 3.08 mm | Pass |
| Mars figure-eight +.9 | 190.19 mm | Existing route gate fails |

The Mars path runs 44 s on the actual yard DEM; controlled surfaces are flat
or uniform 10° slope. The intended flat-y fixture produces no stable family
transfer. The prescribed fallback is the first late-x shell-to-belt family
event at 9.260 s, forecast from 9.160 s. It has no other stable family switch
within ±100 ms, but raw forces chatter; do not call it a clean contact impulse.
No sustained multiple-patch loading above 5% weight is demonstrated.

**Forecast audit.** All 113 unique anchor forecasts compute, comprising 96
uniform primary and 17 truth-conditioned diagnostic anchors. All reconstructed
histories have exactly zero command/requested-command/wrench/normal/nominal/
reference gap, and source controller fingerprints remain unchanged. The 339
50/100/200 ms endpoints are nested, not independent extra cases. Future truth
only selects separately labeled diagnostic windows and evaluates predictions.

| Horizon | Uniform dynamic XY p95 | Constant-velocity XY p95 |
|---|---:|---:|
| 50 ms | 1.27 mm | 1.26 mm |
| 100 ms | 2.25 mm | 4.35 mm |
| 200 ms | 5.47 mm | 12.48 mm |

Uniform 200 ms dominant support accuracy is 92/96 dynamic versus 93/96 holding
the current observed label; dynamic maximum XY error is 29.63 mm. At selected
transfer anchors the endpoint support figures are 14/17 versus 5/17, but these
correlated truth-conditioned samples do not establish physical-event recall.
Corrected 120 ms incoming-warning proxy TP/FP/FN: uniform dynamic 3/0/3 versus
native kinematic 2/18/4; event-conditioned 7/0/16 versus 14/1/9. Preparation
warnings and contact-load forecasts have different meanings; compare these
only as stated proxies, not force-model accuracy or statistical superiority.

Twelve of 113 fitted models miss current-load tolerance (5 uniform/7 event);
all are bracketed, and all remain in accuracy results. The selected late-x
forecast has −1.966 N initial fit residual, predicts loss of wheel load near
+100 ms and dominant shell A at +200 ms when actual support is belt A. In
slope-y at anchor 4.260 s/+50 ms the equivalent point is within .465 mm and
total load within .048 N, but predicted dominant belt A/two loaded patches
disagrees with actual shell A alone. Resultant accuracy is not load-share
or contact-identity accuracy.

**Runtime/limits.** Forecast plus calibration costs 270 ms median, 364 ms p95,
416 ms maximum, with 0/113 meeting a 20 ms budget. Three workers ran concurrently;
history replay, predictor construction and serialization are excluded, so no
real-time claim follows. Measurements remain ideal exact simulation state;
unknown terrain/multi-surface inference and hardware validation are not added.

**Retained errors/corrections.** An unexecuted runner syntax error and a preview
metadata relative-path failure are retained with exact sources/logs. Primary
analysis initially consumed a generator while pooling warnings, incorrectly
zeroing FP/FN. Per-anchor records and endpoint/trajectory metrics were intact.
Original report/source/manifest are sealed; a separate arithmetic correction,
adversarial generator check and final consolidation supply authoritative
`analysis/final_report.json`. No physics/geometry/forecast rerun corrects this.
Independent review recomputes corrected warning counts and trajectory gates.

The fresh late-x case is not a bitwise I-32 reproduction: generated mesh
extent/tessellation is ±1.0 m/51×51 versus old ±.9 m/46×46, both .04 m cells.
Tiny initial numerical differences amplify; no sole cause is inferred. Its
99.45 mm endpoint is not a claimed improvement over old 139.61 mm. Every
forecast is evaluated against its own fresh matched native trajectory.

**Decision/preservation.** Retain live LQR/observer and keep this preview
diagnostic. Motion predictions add useful information, but load fitting,
contact warning reliability, outliers and runtime preclude command adoption
from this study. More elaborate iLQR/particle filtering is not implemented.
Two decoded/hash-verified videos preserve the trajectory outcomes and the
predeclared hard forecast example. Exact test/launch/analysis/render stages,
failures and corrected reports are archived; earlier packs remain unchanged.

**Evidence:** [completed presentation record](docs/iterations/2026-11-25/lqr-contact-forecast/README.md),
[authoritative report](results/lqr_contact_forecast_20261125/analysis/final_report.json),
[forecast summary figure](results/lqr_contact_forecast_20261125/analysis/summary_plot_stage/forecast_summary.png),
[trajectory video](results/lqr_contact_forecast_20261125/videos/native_lqr_trajectory_overview.mp4),
[forecast versus actual](results/lqr_contact_forecast_20261125/videos/contact_forecast_vs_gazebo.mp4),
[review](results/lqr_contact_forecast_20261125/review/final_review.md).

## I-41 — Figure-eight slope/departure and turning-overshoot hypotheses

**Date/status:** 2026-11-25; protocol declared before execution, completed below. The user
steered the interrupted general fit-improvement preflight toward two observed
events: first departure on a small slope and overshoot after direction changes.
The interrupted preflight changed no code and ran no experiment. These user
interpretations are hypotheses, not assumed causes.

**Scope/protocol.** Reuse the exact saved I-40 Mars figure-eight. Define first
local path distance >20 mm sustained >=100 ms after path start, with10/30mm
sensitivity and ±2s reference-time branch restriction. Report along-track lag,
signed normal error and boundary ambiguity. At reference component reversals
with full speed>=5mm/s, distinguish overshoot past a geometric extremum from
moving-reference tracking error; measure actual reversal lag and the full
trajectory rather than treating each component reversal as a stop.

The new dynamic forecast was not actuating this trace; inspect the active
120ms kinematic synchronizer separately, along with LQR/FF/support/heading/
clipping, gains, contacts, terrain and geometric drive authority. DEM tangent
normal is not an actual force-weighted collision normal. Dense private native
forecasts at<=35 declared event anchors are paired with saved-future-command
model replay, explicitly a hindsight diagnostic and not deployable prediction.

**Controlled comparison.** One new44s flat figure-eight retains the exact
reference/phase/yaw/native5mscontroller and matches the global500² DEM collision
grid, with nominal friction and constant saved initial DEM height. Appropriate
initial balancing changes with terrain; this is a whole-terrain comparison,
not isolated local-slope causality or a bit-identical startup. No new Mars run,
controller tuning, gain/observer replacement or automatic sync-off ablation.
No outcome claimed yet. Sources/protocol are preserved before calculations.

**Evidence:** [presentation record](docs/iterations/2026-11-25/figure8-event-audit/README.md),
[protocol](results/figure8_event_audit_20261125/protocol.json),
[reused Mars case](results/lqr_contact_forecast_20261125/campaign/runs/mars_figure8_p090/provenance.json).

### I-41 completed — separate terrain-transition departure from turning response

**Outcome.** No live controller, observer, gain, synchronizer or dynamic-model
change. One reused I-40 Mars execution, one new 44 s flat Gazebo/DART execution
(8,801 guarded calls, no fall), 35 native private forecasts and 35 explicit
offline hindsight-input model replays. The 105 paired nested endpoints are
not additional independent experiments. The dynamic forecast was shadow-only;
the existing 120 ms kinematic synchronizer remained active.

**First departure.** The declared local-path 20 mm/100 ms onset is 6.860 s,
confirmed at 6.960 s; the 30 mm onset is 6.910 s. The 10 mm threshold already
fires during startup at 1 s, and time-aligned 20 mm error starts at 2.690 s,
mostly lag. Around 6.7–6.9 s terrain steepens, shell/belt identities chatter
and belt A requests exceed its ±0.3 m/s simulated bound (about 0.421 m/s at
6.725 s and 0.835 m/s at 6.825 s). At 6.860 s actual belt A/estimated shell A
points differ only 0.183 mm, the gain step is 23.8%, the previous belt command
changes 0.3→0 m/s and shell A changes +0.061→−0.569 Nm. Current motion reflects
preceding inputs; the command at 6.860 s acts over the next 5 ms. Synchronizer
delta/weights are zero at that instant but active earlier, so its contribution
is not excluded.

**Geometry and comparison.** At 6.860 s local DEM grade is 12.60°, actual
platform tilt 8.60° versus reference 12.19° (full up-vector error 4.705°).
The estimated normal differs 0.038° from the projected contact facet. Logged
DEM closest tangent and the facet at equivalent contact XY are not physical
force-weighted contact normals. Flat moving RMS is 16.821 mm versus Mars
50.486 mm; first local 20 mm departure is 17.735 s versus 6.860 s; final error
is 0.115 mm versus 190.191 mm. Exact reference time/XY/V/A are byte-identical.
Flat removes all relief/obstacles and changes standard balanced initial pose
and history. Mars initial error is 15.809 mm, and 12.328 mm at path start;
flat starts essentially centered. This compares whole terrain conditions,
not isolated slope causality.

**Prediction.** All 35 source histories reproduce exactly and paired first
5 ms state, contact and input match. Five initial load fits miss tolerance.
At 6.660 s/+200 ms, normal forecast XY error is 15.128 mm and actual-future-
command replay error is 22.996 mm; at 6.860 s/+200 ms, errors are 10.543 and
11.832 mm. Future command-sequence divergence alone does not explain the gap.
Frozen plane, calibration and contact dynamics remain candidates, not proven
live causes. At 200 ms, onset patch agreement is A 1/5, B 4/5; turn anchors
26/30 for each. Overlapping selected anchors are not population accuracy.
No future states, contacts or terrain feed the model; future actual commands
are used only in explicitly hindsight mode B.

**Turns.** The first reference component reversal at 11.775 s follows the
early departure. Actual reversal lags 1.101 s with zero geometric overshoot
in the declared [−1,+2] s window. The first three Mars turns have zero;
the later three show 9.84/28.02/60.20 mm. Flat shows 8.03/15.62/23.44/28.96/
14.97/26.49 mm, so overshoot does not require terrain relief. Smooth component
reversals are not full reference stops. Differing preceding states prevent
assigning every Mars/flat difference to terrain.

**Development/validation.** The initial saved-data helper included one
out-of-window projection segment and missed exact zero-plateau reversals.
Failing checks, sources and stage 01 are preserved; corrected stage 02 passes
adversarial assertions. All Mars distances, onsets and turn times/lags are
unchanged; the 35-anchor file is byte-identical. No new Gazebo or forecast
rerun was needed. Saved-data helper/history checks are separate from earlier
I-40 integration checks; this is not a new full-repository suite. Exact
pre-change core sources and five old presentation bundles remain unchanged.
Annotated clips replay saved states without new physics.

A secondary exact-segment branch-ambiguity audit was declared after primary
selection; its 1 mm tolerance and temporal grouping do not alter anchors.
No selected departure/turn window has a competing branch under that definition;
remote contenders occur elsewhere near the crossing/start/end. Four geometry
assertions pass. The initial video preview's inset indexing error and exact
source/log are retained; corrected rendering changes no underlying physics.
Independent review corrected exact root-summary geometry aliases (facet angle
versus logged-tangent angle and evaluated versus float32 grade). The original
consolidation/source remain preserved; rounded findings and all experiments
are unchanged. The final summary derives these fields from sealed terrain data.

**Decision.** Keep LQR. The next proposed diagnostic should isolate patch/load
selection and gain/drive handoff around 6.7–6.9 s before weight tuning,
particle filtering or iLQR. Separately investigate flat-turn lag/damping.
No causal ablation or fix was implemented in I-41.

**Evidence:** [full presentation record](docs/iterations/2026-11-25/figure8-event-audit/README.md),
[consolidated report](docs/iterations/2026-11-25/figure8-event-audit/evidence/final_report.json),
[annotated video](results/figure8_event_audit_20261125/prediction/videos/mars_departure_and_direction_changes.mp4),
[shareable bundle](results/figure8_event_audit_20261125/presentation-pack.zip).

## I-42 — Isolate early support routing and incoming-drive preparation

**Date/status:** 2026-11-25; protocol declared before harness implementation
or physics; completed results below. User agreed to the I-41 handoff investigation and asked how to
improve the controller. Improvement remains a hypothesis, not a completed fix.

**Question/change.** Four fresh native-LQR Mars figure-eight runs at phase +0.9
compare baseline, feedback-support-share oracle, preparation mask, and both.
Only intervene during command holds in [4.0,10.0) s; this covers observed belt
preparation starting near 4.38 s and the 6.86 s departure. No simulator or
observer reset; histories carry consequences beyond 10 s. All runs last 44 s.

The oracle supplies current last-1-ms true fractions to feedback gain/holding
torque only, preserving inferred total load. Wrench, normal, estimated records,
geometry, rolling allocation and synchronization records stay native in the
same-state call. Insufficient-load fallback is explicit. This diagnostic has
instantaneous-versus-filtered timing limitations and is not deployable. The
preparation mask zeroes command and nominal-reference target weights while
private preview/plane updates continue. This tests both preparation effects,
not torque cancellation alone. LQR gains, estimator and defaults are unchanged.

**Comparison.** Exact pre-4 s command/history prefix and state at activation;
fresh baseline versus full I-40 trace; primary [6.4,7.4] s and recovery
[7.4,10] s plus full-route metrics. Retain path error, lean, clipping, command
steps, existing route gates and descriptive factorial interaction. Screen
preparation-off for at least 10% lower primary local-path RMS, completion,
peak lean no more than +0.5° and moving route RMS no more than +5%. These are
provisional screens, not adoption criteria; one run per arm is not robustness.

**Prior evidence/limits.** I-25 true-share and full-record interventions on a
different late phase −1 event all failed gates and worsened peak lean. Do not
assume better labels fix the issue or repeat a broad record replacement as an
identity-only test. The current 200 ms dynamic preview remains unused/offline.
Preserve 55 pre-change source origins and six old bundle hashes before work.
No new particle filter, iLQR, weights, actual robot or physical motor limits.

**Evidence:** [iteration record](docs/iterations/2026-11-25/handoff-factorial/README.md),
[declared protocol](results/handoff_factorial_20261125/protocol.json).

### I-42 completed — initial departure persists; preparation has later tradeoffs

**Execution and invariance.** Exactly four fresh 44 s Gazebo/DART cases, no
retries, maximum three concurrent isolated processes. All finish without a
fall; 35,204 guarded command evaluations include four unactuated terminal rows.
All arms have the same pre-4 s inputs and exact state/extended controller
history at activation. The fresh baseline reproduces all 17 common I-40
precision fields and cached I-41 path geometry bit-for-bit. References match.
LQR gain-bank settings, observer/contact-estimation code and global defaults
remain unchanged; the diagnostic changes load-based gain blends and/or
preparation command/reference weights exactly as declared.

**Primary negative result.** Every first sustained 20 mm local-path departure
remains 6.860 s. Primary local RMS is 38.661/38.850/38.548/38.792 mm for
baseline/feedback shares/preparation mask/both. Masking improves this by just
0.29%, failing the predeclared 10% early-improvement screen; its primary peak
local distance slightly worsens. First 10/30 mm threshold times are also
unchanged. Correcting the tested feedback load path and removing preparation
do not remedy this early event.

| Arm | Moving RMS mm | Peak timed error mm | Final error mm | Peak relative lean deg | Settled / all old gates |
| --- | ---: | ---: | ---: | ---: | --- |
| Baseline | 50.486 | 190.901 | 190.191 | 8.709 | No / Fail |
| Diagnostic true feedback shares | 41.635 | 85.335 | 8.804 | 5.323 | No / Fail: settling |
| Preparation masked, 4–10 s | 41.681 | 97.401 | 11.758 | 6.352 | Yes / Pass |
| Both | 45.355 | 101.198 | 26.032 | 8.600 | Yes / Fail: attitude |

**Later benefit and regression.** Masking lowers moving RMS 17.44% and passes
all original route gates in one deterministic run. This is distinct from the
failed new early-event screen. A separately declared saved-data check of all
six original turns reveals four worse overshoots, one improved and one
unchanged. First-turn lag falls from 1.101 to 0.832 s while geometric overshoot
increases from zero to 18.05 mm. All turns occur after native preparation
resumes at 10 s; differences carry earlier physical/controller history.
Do not promote the timed mask or assume old route gates ensure better turns.

**Scope checks.** Each intervention spans 1,200 held commands. True shares
are eligible 1,200/1,200 oracle-only and 1,199/1,200 combined, with one explicit
low-truth-load fallback; materially changed shares occur on only nine calls
per oracle arm. Inferred total load is preserved exactly, all seven same-state
invariants pass, and both mask levels/preparation increments are zero while
private preview/plane computations continue. No injection/mask outside window.
First oracle command/state differences occur at 6.725/6.730 s; first mask
command/state differences at 4.380/6.700 s. Feedback-only truth does not replace
geometry/rolling feedforward or remove instantaneous-versus-filtered timing
confounds, so negative results do not establish estimator irrelevance.

**Shared-demand audit.** A separately declared saved-data decomposition finds
that at 6.825 s all four correctly select belt A yet request 0.822–0.835 m/s
against 0.300 m/s. Baseline LQR contributes +0.8438 m/s: attitude +0.5455,
angular rate +0.2021, linear velocity +0.0747, position +0.0192 and joint rate
+0.0022. Rolling feedforward adds −0.0091, preparation zero. Actual/desired
tilt is 7.641/12.031°, full up-vector error 5.294°. Thus common loaded-drive
balance demand precedes the routing switch. At 6.860 the oracle avoids the
baseline's shell-routing error but retains the same departure. All 36 selected
snapshots have zero desired angular-rate components while desired lean changes.
Exact grouped terms reconstruct saved LQR after its float32 cast; largest
normalized component residual 2.30e−8. This identifies a candidate bottleneck,
not proof that changing references will fix it.

**Decision.** Keep defaults. Next candidate: shape an attainable smooth tilt
reference and its consistent desired tilt rate, keeping final estimated-ground
lean and existing heading behavior. Test reference consistency/loaded-drive
authority before adopting another estimator/controller or weakening balance
feedback. A measured-state preparation gate remains a separate candidate with
turning regressions to resolve. Neither candidate is implemented in I-42.

**Validation/corrections.** Twenty-one unique pure harness contracts pass in
two numerical environments; environment repetitions and repeated I-41 geometry
checks are not additive full-repository tests. Independent scope QA passes
all four cases. Initial analysis compared float32 bounds against double
provenance exactly (2.384e−8 gap); initial QA assumed float64 rollout fields.
Both failures and exact sources are retained; corrected checks use documented
metadata tolerance/exact float32 cast while precision clocks/histories stay
exact. No physics rerun. Initial video footer/source is retained; later
presentation refinement exposes early-screen failure alongside the original
route-gate pass. Launch-source hashes were unchanged at campaign completion;
renderer refinements happened later. All 55 pre-change origins and six older
bundles remain preserved. Raw sources, failed stages and video are retained.

**Evidence:** [full record](docs/iterations/2026-11-25/handoff-factorial/README.md),
[primary report](docs/iterations/2026-11-25/handoff-factorial/evidence/analysis/stage01/report.json),
[turn regression](docs/iterations/2026-11-25/handoff-factorial/evidence/analysis/turn_addendum/report.json),
[shared feedback demand](docs/iterations/2026-11-25/handoff-factorial/evidence/shared_path_audit/README.md),
[early-event video](results/handoff_factorial_20261125/videos/handoff_factorial_comparison.mp4),
[presentation bundle](results/handoff_factorial_20261125/presentation-pack.zip).

## I-43 — Bounded tilt target with a consistent desired tilt rate

**Date/status:** 2026-11-25; declared before implementation and tests; completed below. User
explicitly authorized the I-42 reference-generator proposal. No result or
default promotion is presumed. Preserve 83 source/test origins and seven old
bundles before edits; add an opt-in module/controller integration and tests.

**Question.** Does an attainable-reference candidate reduce the common early
loaded-belt demand and path departure without hiding raw-target balance error
or worsening direction changes? I-42's 0.83 m/s request against 0.30 m/s and
zero desired angular rate during changing lean motivate, but do not prove,
this hypothesis. Previous preparation masking passed old route gates yet
worsened four turns; those negative results stay relevant.

**Declared design.** Two-stage bounded tanh cascade in the 2D tilt chart,
time constant 0.08 s, chart rate <=60°/s, derived chart acceleration <=1500°/s².
Integrate previous held input with convex SSP-Heun substeps <=1 ms; then
register current observer-derived target. Initialize at 4 s with exact native
quaternion/zero rate, remain enabled through the route. Generate analytic
tilt rate and map it through the SO(3) left Jacobian/equilibrium rotation and
actual-body frame. Do not differentiate carried actual yaw or add its rate.
Preserve static ground lean and heading behavior. These caps are declared
numerical settings, not measured hardware or proven physical attainability.

**Comparison.** Three fresh 44 s same-phase +0.9 Mars runs: native, shaped
angle with zero rate, shaped angle with consistent rate. All synchronization,
contact estimation, rolling references, gain-bank settings and timed motion
program remain native. Default feature None retains legacy parameter output.
Advance generator once per command, clear on reset, preserve independent state
in native private clones. Test quaternion/frame/causality/bounds/convergence,
default saved-history behavior and integration before new physics.

**Fair metrics/screen.** Compare shaped-target and raw/native-target lean
separately, plus absolute tilt, nominal path, demand, clipping and all six
I-41 turns. Recompute raw-reference settling/route gates; a moved target must
not manufacture balance success. Primary window6.4–7.4 s, demand6.6–6.9 s;
require >=10% reduction in both primary local RMS and peak belt-A request,
raw peak lean <=baseline+0.5°, moving RMS <=1.05baseline, declared peak/final
tracking bounds and each turn no worse than baseline+max(2mm,5%). Candidate
is consistent-rate only; angle-only remains an ablation. No retuning.

**Conditional regression.** Only a full main-screen pass opens the historical
five-case suite: reuse the exact-source +0.9 pair and add eight fresh runs for
figure-eight +0.3/−1, triangle and out-and-back. At most 11 new executions;
overlapping reused pairs are not additional experiments. No automatic global
adoption, new estimator/controller family or hardware claim.

**Evidence:** [iteration record](docs/iterations/2026-11-25/tilt-reference/README.md),
[protocol](results/tilt_reference_20261125/protocol.json),
[ownership/source plan](results/tilt_reference_20261125/implementation_plan.json).

### I-43 completed — early demand improves; whole-route acceptance fails

**Implementation.** Added optional tilt_reference.py and the nested
OffroadParams.tilt_reference setting, None by default and omitted from legacy
as_dict output. Reset clears state; the raw accessor stays pure. One update
per command shapes the angle and analytically supplies the tilt rate in the
actual-body angular-velocity frame, without measured yaw differentiation.
The initial 4 s command returns the exact old quaternion and zero rate. The
only existing source modified is offroad_control.py; the module and two test
files are new. Gain bank, observer, locator, geometry, rolling allocation,
holding torque and synchronization code remain unchanged. No default switch.

**Tests/compatibility.** 109 unique selected tests pass in both environments:
32 new (20 math, 12 controller/clone/forecast) and 77 existing cases. These are
subsets; repetitions/independent overlapping stages are not additional unique
tests. Independent 100-case numerical audits verify rotation derivatives,
smooth-flow Jacobian and SSP integration, not robot trials. Full guarded
saved-measurement replay over 8,801 old observations reproduces commands,
observer wrench, normal, nominal history and references bit-for-bit. Fresh
Gazebo baseline reproduces all 17 common I-40 precision fields exactly.

**Experiments.** Three fresh 44 s +0.9 Mars figure-eight executions: native,
shaped angle with zero rate, shaped angle with consistent rate. All finish
without falling. Same nominal time/XY/V/A and comparable dynamic histories
through activation, including exact first active output. Auxiliary preactive
clock bookkeeping differs by design and is recorded in full fingerprints;
common/native plus canonical uninitialized state matches. No true contacts or
terrain enter command; solved truth is recorded afterward by evaluation only.

| Metric | Baseline | Angle only | Consistent rate |
| --- | ---: | ---: | ---: |
| Early local-path RMS mm | 38.661 | 25.889 | 29.893 |
| Peak belt-A request m/s, 6.6–6.9 s | 0.835 | 0.376 | 0.491 |
| Primary requested-clipping fraction | 9.0% | 3.0% | 4.5% |
| First sustained 20 mm departure s | 6.860 | 6.830 | 6.820 |
| Moving timed-position RMS mm | 50.486 | 61.863 | 52.180 |
| Final timed-position error mm | 190.191 | 63.058 | 35.605 |
| Full raw/native-reference peak lean error deg | 8.709 | 13.135 | 13.581 |
| Full used/shaped-reference peak lean error deg | 8.709 | 2.399 | 6.973 |
| Full absolute platform tilt max deg | 13.784 | 13.647 | 13.652 |

**Partial benefit.** Consistent-rate early RMS falls 22.7% and peak demand
41.2%, although 0.491 m/s still exceeds the 0.300 m/s simulation bound. First
event amplitude/duration decrease, but onset moves 40 ms earlier rather than
being prevented/delayed. Primary raw peak lean rises only 5.328→5.580°, within
the declared +0.5° tolerance. Full moving RMS rises 3.35%, within its declared
5% tolerance, while peak/final error improve. Angle-only does better on early
error/demand but worse on primary raw lean and route RMS; it remains an
ablation, not an outcome-selected substitute.

**Regressions and decision.** Full raw-reference error rises 8.709→13.581°,
failing the +0.5° condition. A lower shaped-target error would conceal that
tracking mismatch; it is not evidence of toppling, and all absolute tilts are
similar. Four of six fixed turn overshoots worsen: first 0→24.469 mm, third
0→33.272, fourth 9.836→35.306, sixth 60.204→94.125. First reversal lag improves
1.101→−0.035 s but spatial overshoot grows; fifth reversal is not sustained
within the fixed window despite smaller overshoot. The overall predeclared
screen fails. Keep native default; retain the optional prototype and negative
results. No post-outcome retuning, no conditional eight executions, exactly
three physical runs and zero retries. Further parameter/candidate work is
separate; no validated overall improvement is claimed.

**Raw QA.** Both enabled histories replay exactly over 8,801 inputs: one
initialization plus 8,000 advances each, substeps <=1 ms, independent frame
error <=3.34e−16 rad/s. Observed chart rate36.25/45.12°/s and acceleration
823.89/813.42°/s² remain within60/1500. The latter is a chart bound, not body
component acceleration or measured motor attainability. Raw/shaped summaries
and settling/gates are both preserved with correct Gazebo/DART metadata.

**Retained development.** Initial19-test math stage lacked the preactivation
backwards-clock case; review corrected it and expanded to20 without replacing
the first snapshot. Harness stages9/12/13 overlap; a ROS pytest-plugin failure
occurred before collection and was corrected by isolated plugin loading.
An independent raw-QA 3.5e−13 rad discrepancy came from full-precision mass
metadata versus actual rounded model XML; exact model-constant correction and
failed source stage are preserved, with no raw/control/simulation change.
Initial renderer compile/preview and later presentation refinements remain
separate. Runtime source lock126 references stayed unchanged through physics.
All 83 pre-change source/test origins and seven older bundles are retained.

**Evidence:** [full iteration record](docs/iterations/2026-11-25/tilt-reference/README.md),
[main report](docs/iterations/2026-11-25/tilt-reference/evidence/analysis/stage01/report.json),
[comparison video](results/tilt_reference_20261125/videos/tilt_reference_comparison.mp4),
[conditional-run decision](results/tilt_reference_20261125/regression_decision.json),
[presentation bundle](results/tilt_reference_20261125/presentation-pack.zip).

### I-44 proposed — remember observed terrain for contact preview (2026-11-26)

**Question.** Can depth observations captured before arrival improve future
contact geometry when the wheel later occludes the surface? This could help
on the first traversal if the terrain was visible ahead. The bump remains a
plausible contributor, not a complete proven explanation for drift/overshoot.

**Current architecture audit.** The I-40–I-43 native baseline uses observer-only
`hardware` mode, least-squares allocation, synchronization enabled and tilt
shaping disabled. It includes support inference/filtering, timed trajectory and
lean references, gain-scheduled LQR, rolling/static feedforward, 120 ms incoming
drive preparation, clipping and low-load handling. Its exact simulated body and
joint state is not a real localization pipeline. Existing cameras render the
scene; no robot depth/LiDAR ingestion, SLAM or persistent sensed terrain map
was found. The 200 ms dynamic forecast remains a shadow diagnostic. Generic
`OffroadParams()` still defaults to `terrain_aware`; this audit does not claim
all repository modes are observer-only.

**Proposed change/comparison.** Keep LQR unchanged. First use the saved native
Mars +0.9 trace with a finite-view, occlusion-aware ideal range adapter and
explicit perfect-pose registration. Compare observer-plane, current-frame-only
and accumulated-memory geometry under the same motion preview. Preserve
unknown regions, acquisition timestamps, causal pose history and uncertainty;
score coverage/abstentions as well as geometry and warning timing. Only the
sensor adapter may access scene geometry. Truth contacts remain evaluation-only.
Declare sensor settings and quantitative gates before any execution.

**Limitations/decision.** Map geometry cannot supply actual load shares,
friction or slip, and general multiple-surface contact remains unverified.
Mars visual heightmap/collision-mesh differences and robot self-occlusion must
be accounted for. A first ideal replay would establish utility of visibility
and memory only; pose drift/latency and a real sensor frontend come later.
No runtime/default changes, new simulations, sensor results or adoption. Keep
the failed I-43 whole-route screen and unresolved overshoot visible.

**Evidence:** [design and experiment proposal](docs/iterations/2026-11-26/terrain-map-preview/README.md),
[source audit](docs/iterations/2026-11-26/terrain-map-preview/source_audit.json),
[dated presentation notes](docs/iterations/2026-11-26/README.md).

**User clarification, 2026-11-26.** Replace the initial single-view starting
proposal with four virtual depth cameras around the platform: changing yaw means
one camera need not face the travel direction. Proposed azimuths are spaced
90 degrees apart; mounts, downward angles, overlapping fields of view and actual
ground coverage must be declared/checked before execution. Fuse all four views
in one causal terrain memory. Use exact simulated body pose and velocity for
control and capture-time registration at this stage; developing a state estimator
or SLAM is deferred. The latest-frame comparison now uses all four cameras.
This is a proposal revision only; no sensor implementation or new run occurred.

### I-44 implementation started — four-camera shadow replay registered

**Authorization and scope.** The user approved proceeding with four depth views
and exact simulated body state. Add separate range-adapter and observed-terrain
memory modules, focused tests and an offline campaign runner. Existing LQR,
observer, allocation, synchronization, defaults and old rollouts stay unchanged.

**Registered before campaign outcomes.** Four platform-mounted views at body
yaw offsets 0/90/180/270°, 45° downward, 64×48 pixels, 100° horizontal field of
view, 0.08–2 m Euclidean range, 20 Hz capture and 50 ms delivery latency. Use
capture-time exact pose. Static 10 mm observed cells and 40 mm local plane fits
require observed query cells, surrounding support and declared fit/ambiguity
checks. Query only delivered observations; current-view and memory arms use the
same four cameras and identical constant-velocity motion previews.

**Comparison.** Reuse the saved 44 s native Mars +0.9 figure-eight; no new
Gazebo execution or changed commands. Evaluate 119 unique anchors (109 uniform,
11 dense near 6.7–6.9 s, one overlap) at 50/100/200 ms. Separate geometric surface
coverage/error from future actual-contact candidate error, which also includes
motion-model error. The observer-plane comparator is a newly constructed
current tangent, not an exact reconstruction of the cached live synchronizer.
Collision-mesh face normals are geometric proxies, not saved force-weighted
contact normals. Unknown and rejected-fit queries remain in coverage totals.

**Gates and preservation.** Register integrity fixtures and all-query utility
criteria before replay. Source/old-bundle snapshots precede implementation;
failed setup/test/render stages must remain visible. A useful geometry result
would justify sensor work, not live-controller adoption or an overshoot claim.

**Evidence:** [registered protocol](results/terrain_memory_20261126/protocol.json),
[pre-execution clarifications](results/terrain_memory_20261126/protocol_clarifications.json),
[pre-change source/evidence manifest](results/terrain_memory_20261126/pre_change/manifest.json).

### I-44 completed — memory recovers terrain; contact forecasts still regress

**Implementation/checks.** Added only separate terrain_depth.py,
terrain_memory.py, the offline runner and three focused test files. Existing
LQR/observer/allocation/synchronization/defaults remain unchanged. Final selected
suite: 75 unique cases in each environment (51 new, 24 existing); repeated and
earlier overlapping stages are not extra tests. Exact final sources and both
logs are sealed. Initial71-case smoke lacks a dedicated complete pre-command
snapshot/log; that limitation is retained. A one-ulp sloped-pole failure was
reproduced/preserved and fixed minimally before contact-preview execution.

**Execution.** One reused44s Gazebo/DART Mars +0.9/yaw45° history, zero new
physics executions. 881 four-camera batches (3,524frames), 119 unique anchors
and357 anchor/horizon pairs evaluated by3 methods. The109 uniform and11 dense
anchors overlap once; report strata separately. No future frames/terrain truth
enter the mapper or preview. Shared CV agrees with independent MuJoCo
integration within2.22e−16; original inputs/commands remain unchanged by hash.

**Registered primary result.** Uniform terrain availability is observer327/327,
latest-four0/327, memory277/327 (84.71%). Latest frames contain terrain but cannot
see those underbody query locations. Memory covered heightRMSE0.683mm and
normalp904.496° satisfy all four declared terrain-utility gates. Dense6.7–6.9s
memory coverage is only3/33, with1 usable contact candidate. First usable
surface preview is6.78s/+200ms; this does not establish dependable anticipation
of the original first-deviation event. No camera/map parameter retuning.

**Post-registered matched supplement.** On277 identical surface pairs,
heightRMSE1.274→0.683mm and normalp909.450→4.496° improve, while their medians
worsen (0.0556→0.3025mm,0.907→1.414°). On271 identical future-contact pairs,
nearest-candidate-to-equivalent-point RMS worsens7.903→11.304mm; memory is
better53/worse218 pairs. The metric includes shared CV motion error and is
optimistic for ambiguous candidate sets; it does not measure load sharing or
force accuracy. Unloaded fallback points are excluded. Geometric family
warnings include false changes, retained explicitly in the raw report.

**Decision/limits.** Retain four-view memory as an offline geometric prior;
do not adopt it into live gains/torques/transitions. Passing the sensor-utility
screen is not controller acceptance. Resolve early visibility and the contact
geometry/motion mismatch before live comparison. Ideal depth, exact body state,
static2.5D fits and compiled-face normal proxies remain assumptions; no SLAM,
general multiple-surface validation, real-time or hardware claim. Drift and
overshoot are unchanged because this is shadow replay.

**Independent QA/preservation.** Full depth pose/latency/calibration/source-mesh
checks and64 direct-triangle ray samples pass. Map QA verifies causal prefixes,
snapshots, shared CV, reconstruction and raw reductions. QA scope/parser
failures are preserved and corrected separately; primary data is unchanged.
Both positive terrain results and adverse contact results appear in the video
and presentation record. Large478MB derived map snapshots stay local; the
bundle retains raw inputs needed to regenerate them.

**Evidence:** [completed record](docs/iterations/2026-11-26/terrain-map-preview/README.md),
[primary report](results/terrain_memory_20261126/campaign/analyze_stage01/report.json),
[matched supplement](results/terrain_memory_20261126/analysis/matched_pairs_stage01/report.json),
[video](results/terrain_memory_20261126/videos/terrain_memory_shadow.mp4),
[presentation bundle](results/terrain_memory_20261126/presentation-pack.zip).

### I-45 proposed — one decision test before more contact-preview development

**Question.** The user sees no driving improvement and asks whether continued
investigation is worthwhile. I-44 was unchanged-command replay, so its video
cannot measure a driving benefit; its separate contact-point forecast worsened.
Avoid expanding cameras/SLAM or changing live feedback on that evidence.

**Proposed comparison.** Reuse I-44's fixed119 anchors/three horizons. Freeze
each map and current observer tangent at the anchor. Evaluate both providers
with existing CV configuration and with actual saved future body/joint
configuration. Future pose is explicitly diagnostic hindsight; no future depth,
terrain, observer update or solved contact enters generation. Evaluate future
contact records afterward. Report all-slot coverage, early abstentions and
fixed commonly eligible errors; separate single contacts from multi-contact
equivalent averages. No source/settings change or new run is performed now.

**Decision rule.** If memory remains worse with actual configuration, park
current map-to-contact/control integration: motion extrapolation alone cannot
explain the disadvantage. If memory helps only with actual configuration,
investigate motion prediction next. Missing early observations remain a separate
coverage limit. Exact numerical protocol/matching/effect thresholds must precede
execution; this is a proposal, not a registered or completed experiment.

**Prior evidence/limit.** I-41 used future commands, not actual future states;
I-42 feedback-share truth did not move the first departure and documented large
balance demand/clipping. Earlier broader record oracles used another phase/
window and cannot rule out every full-information live experiment. A broad
new live oracle is deferred in favor of this narrower diagnostic. LQR/reference
feasibility and flat-ground turning remain the next driving questions if this
particular forecast has no useful advantage. Existing negative trials remain.

**Evidence:** [proposal and stopping branches](docs/iterations/2026-11-26/contact-preview-pose-isolation/README.md),
[I-44 matched results](results/terrain_memory_20261126/analysis/matched_pairs_stage01/report.json).
I-44 sealed source/data/archive are unchanged; living notes/log receive this
later proposal. No new tests or performance claim.

### I-45 registered — hindsight configuration test authorized

The user approved proceeding. Keep all I-44 settings and119 anchors/three
horizons; four conditions give1,428 rows over357 unique slots. Add separate
diagnostic module/runner/tests only. Depth, original commands and previous
results are reused; no new scene/physics/controller execution. Future qpos
(body and all three joint configurations) is explicitly hindsight, used with
zero extra horizon/velocity under the unchanged geometric preview. Map and
observer provider knowledge stay at the anchor. Generation precedes truth scoring.

Before outcomes, logger audit refines primary truth to "single resolved-contact
patch mean": total counts above0.05N equals1, one patch exceeds declared load
threshold, selected point finite, other-patch load<=0.05N. Weak contacts may
remain in the mean; do not call it an exact physical collision point. Preserve
legacy global averages separately and retain the last1ms contact/state convention.

Register fixed four-way complete/nonempty matching without dropping wrong
identities. Minimum30 pairs/50% eligible support; material RMS gain>=10% and
>=0.5mm, p95<=observer+0.5mm, matched identity loss/ambiguity gain<=5pp.
Oracle-map complete/nonempty uniform coverage>=70% and <=5pp loss vs CV-map,
not vs observer extrapolation. Insufficient or mixed results do not justify
integration. These are diagnostic branch rules, not a control success gate.

Preserve pre-change110 source files and14 older bundles; sealed I-44 runtime
and test hashes initially match. Require full CV reproduction and causal-prefix
checks before interpreting any oracle contrast. No outcome or final test count
is claimed at registration.

Evidence: [protocol](results/contact_preview_pose_20261126/protocol.json),
[registered record](docs/iterations/2026-11-26/contact-preview-pose-isolation/README.md),
[pre-change manifest](results/contact_preview_pose_20261126/pre_change/manifest.json).

### I-45 completed — motion matters; no material map-contact advantage

**Implementation/scope.** New contact_pose_diagnostic.py, runner and two test
files only; all previous runtime/scripts/tests/settings stay unchanged. Rebuild
anchor-limited memory from saved depth; generate observer/memory×CV/actual-qpos
before truth scoring. No scene, future depth/observer update, physics or
controller call. Stream the first old map prefix without duplicating 478 MB.

**Integrity.** 1,428 rows / 357 unique slots complete. All 714 CV rows reproduce
I-44 within 1e-10 with zero failures; all 119 delivery prefixes match, first
17,595-cell prefix exactly. Source/input hashes and map locks pass. Offline
runtime 45.56 s; no real-time or new-robot-trial claim.

**Registered primary outcome.** Among 327 uniform slots, 292 meet the resolved
patch-mean rule and 244 are complete/nonempty across all four conditions
(83.56% of eligible). No predicted identity filtering. RMS mm: observer CV
7.951, memory CV 11.492, observer actual-pose 7.476, memory actual-pose 7.722.
Actual configuration improves memory 32.8% but leaves it 0.245 mm / 3.28% worse
than observer. Both registered material RMS gains fail; other quality/support/
coverage checks pass. Motion contributes substantially; no unique residual
cause or uniform failure is claimed.

**Mixed metrics.** Actual-pose memory median 3.516 mm versus observer 0.209 mm
and patch membership 233/244 versus 244/244 are worse. Its p95 18.413 versus
19.402 mm and maximum 20.885 versus 34.231 mm are better. Legacy 271-pair CV
scores preserve 7.903/11.304 mm; actual-pose gives 7.393/7.602 mm. Keep these
global averages separate from primary resolved patch means, which may include
weak contacts and retain the last-1ms timing convention.

**Coverage/onset.** Both memory branches have 276/327 complete/nonempty uniform
previews. Dense actual-pose centre support rises 3→7/33, but all seven have
incomplete contact-foot regions: zero complete previews versus CV's one.
No dense four-way matched RMS exists; accurate future configuration does not
establish a fix for the first departure.

**Decision.** Apply registered branch: park current map-to-contact integration.
Keep native LQR/observer/feedforward/synchronization unchanged and memory
offline. No post-outcome tuning/new live oracle. Return to separately declared
reference/actuator feasibility and turning work for driving improvement. Terrain
sensing generally is not rejected; local geometry/smoothing, ideal rims,
averaged targets and timing remain possible residual contributors.

**Validation/development.** 61 unique selected tests pass in both environments
(28 new + 33 existing); repeated stages/environments are not added. Independent
raw QA verifies all rows, truth, poses, masks, statistics and gates. A 1e-16
quaternion fixture failed by 1.11e-16; source/log and corrected legacy-equivalence
check are retained without algorithm change. Unqualified-python preflight 127
was corrected before calculation. Presentation active-log manifest correction
is preserved; scientific/media outputs stay unchanged. Source/log/plots/QA/
video/bundle retain favorable and adverse findings.

**Evidence:** [completed record](docs/iterations/2026-11-26/contact-preview-pose-isolation/README.md),
[primary report](results/contact_preview_pose_20261126/campaign/stage01/report.json),
[independent QA](results/contact_preview_pose_20261126/review/final_report.json),
[diagnostic video](results/contact_preview_pose_20261126/videos/contact_pose_diagnostic.mp4),
[presentation bundle](results/contact_preview_pose_20261126/presentation-pack.zip).

### I-46 executed / analyzed — current filtering retained

**Question/current stack.** User requests the prior LQR/momentum-observer/
contact-feedforward baseline and asks whether misassignment from lag is
inevitable. That selected live baseline was never replaced by camera outputs.
It has active 120 ms CV incoming-drive preparation; newer dynamic/map contact
forecasts remain offline. Inferred records affect rolling references; inferred
shares blend LQR gains and holding torques. Native least-squares constraints
are not load-share weighted. Keep estimator complexity fixed for this audit.

**Finding/limit.** Observer interval-mean wrench is filtered at 100 rad/s,
nominal 10 ms time constant, then located against current configuration. A
time constant is not a fixed delay. Current geometry plus filtered history can
produce premature, late or chattering support labels. I-41 records both leading
belt-A assignment at 6.725 s and trailing shell-A assignment at 6.860 s. Separate
normal/load filters are not the direct support-label filter. Causal sensing
needs evidence after an unknown force change; large wrong-drive commands need
not be treated as inevitable.

**Proposed comparison.** Keep commands unchanged. Reconstruct already-available
interval-mean versus filtered momentum-observer wrench on saved 6.4–7.4 s
measurements; apply identical locator/current configuration. Compare routing,
geometry margins, gains/holding torques and command steps, with explicit
truth/interval timing and noise limits. Register exact criteria before any
execution. This is a diagnostic, not an adopted fast-routing controller.

**Decision constraints.** If useful, separately test transition detection versus
smoothed force magnitude and controller tolerance of ambiguity, accounting for
existing gain blending/preparation. Do not blindly add hysteresis, fixed time
advance or drive blending. I-42 true-share feedback avoided one switch without
preventing departure; demand was already 0.835 vs 0.300 m/s. I-25 interval-mean
truth shares regressed on another event. Better routing is not a promised cure
for saturated tracking. Keep feasibility/turning questions separate. This was
the original proposal; the approved execution follow-up is recorded below.

Evidence: [architecture and proposed audit](docs/iterations/2026-11-26/support-routing-timing/README.md).
Earlier sealed sources/reports/bundles remain unchanged.

**Approved execution follow-up (2026-11-26).** Implemented new shadow-only audit
module/runner and 24 focused tests, passing in both environments with final
sources unchanged. Registered protocol/clarifications before scientific
outcomes. Geometry-only Mars scan rejected all 2,091 candidates under the first
1 mm RMS / 3 mm planarity rule; an independently checked, explicitly revised
3 mm / 10 mm rule yielded 16 candidates. Selected center (-2.3,8.4), fitted
slope 4.100 degrees, RMS 2.776 mm, rock/lava distance 1.176 m. Slow 18 cm
out-and-back, phase 1.10 rad, yaw 45 degrees, 16 s, plus flat-plane companion.
Historical 44 s replay and separate stepping fixtures launched; native routes
require a passed hash-bound stepping comparison. Raw/effective support shares,
last-1-ms versus mean-5-ms truth, pure gain/holding sensitivity and local paired
wrench noise are distinguished. Registered timing/error/command/noise/coverage
gates precede outcomes. No faster controller or new estimator is actuated.
Full registration, negative site-selection result and limitations are in the
linked I-46 record.

**Completed result.** Both 16 s native cases completed with five raw 1 ms
samples per 5 ms interval. Both transfer directions and the exposure guard pass.
Seven common stable family transitions give 0 ms median absolute timing benefit.
Mars mismatch-equivalent duration improves 5→0 ms, flat stays 10→10 ms. The
following-hold diagnostic stays Mars 5→5 ms / flat 0→0 ms, so improved actuation
is not demonstrated. Maximum normalized requested steps are unchanged at
0.39916 and 0.001515. Static paired wrench-noise and false-switch gates pass;
timing and per-case absolute-benefit gates fail. Historical last-1-ms mismatch
improves 90→55 ms, but the first correcting cue at 6.725 s follows belt-A demand
at its bound at 6.700 s; the maximum requested jump remains 2.78247. Keep the
filter and native stack. No live candidate or tracking improvement is adopted.
The simple route supplies handoff regression evidence; later improvement should
revisit saturation and turning response.

**Validation and failures.** 54 distinct selected pytest cases pass in each
environment (24 new + 30 existing; not the full repo suite). Separate bridge
fixtures match full states/contacts exactly; 8,801 historical command/reference
rows reproduce bit-for-bit. Independent reconstruction of 32,000 raw route
substeps matches mean loads and wrenches. The first flat setup failed with zero
commands because a zero-coefficient plane feature still declares nonflat terrain.
A separate frozen flat-only driver copy corrects the constructor and uses a
fresh output directory; the original failure is intact. The generated flat cache
was reused, but no previous simulator state existed. Independent review caught
floating event ties before reduction; failed source/check and corrected review
are retained. The raw checker JSON-serialization failure is retained and fixed
only in a new stage. Source, protocol and plugin proofs remain bound. See the
I-46 record for reports, media, compact evidence and scope.

Evidence: [video](results/support_routing_timing_20261126/videos/support_routing_timing.mp4),
[canonical report](results/support_routing_timing_20261126/analysis/stage01/report.json),
[independent numerical QA](results/support_routing_timing_20261126/review/reduction_numeric_stage01/report.json),
[presentation bundle](results/support_routing_timing_20261126/presentation-pack.zip).

### I-47 — presentation study guide and saved-log investigation

**Request/scope.** Explain the current dynamics, LQR, rolling/holding feedforward,
momentum observer, support estimator and active geometric preview, and inspect
prior saturation, weak-authority, contact-timing and turning evidence. The user
requested a PDF for presentation preparation and no new simulation; cameras
and deployment are excluded from the talk scope.

**Work.** Produced a 33-page study guide with a five-minute outline, equations,
worked examples, source/method citations, attribution and practice questions.
Read-only audits recheck saved inputs/component sums, analytic drive geometry,
41 contact-event samples, seven transfers and six turn events. Source snapshot
preserves 145 origins and hashes 16 prior presentation bundles.

**Findings.** The final clip enforces input bounds; the unconstrained Riccati
cost and native reference allocation do not anticipate feasible total commands.
At6.825s, beltA request0.8347418461 equals LQR0.8438042577 minus rollingFF
0.0090624115, with88.604% of LQR from attitude/rate and applied0.3000m/s.
A single-shell configuration can lose a rolling direction; a separate31.650s
sample has condition number3961 and huge rate references. Neither mechanism
is automatically the other's cause. Lockstep physics does not advance during
Python computation; these logs do not establish compute-delay-induced staleness.
Wrench memory, geometry and solver/state conventions remain separate. First
Mars turn shows delayed reversal without geometric overshoot; flat also has
turning overshoot. Existing tradeoffs/negative trials remain unchanged.

**Decision/validation.** Keep current controller unchanged; propose consistent
reference/control feasibility and turn-response work without executing it here.
No new simulation, controller/observer evaluation, deployment claim or new
repository-test count. Draft math/layout failures and scientific wording
corrections are retained. Independent scientific/layout and final artifact
checks accompany the PDF.

Evidence: [study guide PDF](docs/iterations/2026-11-26/presentation-preparation/control-and-observer-study-guide.pdf),
[iteration record](docs/iterations/2026-11-26/presentation-preparation/README.md).

### I-48 — contact clock and radius-convention diagnostic

**Scope.** User requested clarification of soft effort cost versus hard output
limits and further investigation from existing contact records. No new physics
or controller/observer evaluation. Preserve prior source/narrative snapshots
and hashes of 17 earlier presentation archives.

**Method.** Register prior/current pose proxy × raw/radial-R individual-point
projection on I-46 saved1ms admitted smooth contacts with normal load>0.05N.
Exclude firstsubstep; verify clock/iteration/reset continuity. Hold point/tag/
load fixed. Compare the actual C++ radius-normalized band convention rather
than treating raw equivalent point/updated pose as identical to admission.

**Result.** Mars17,107 eligible records: postraw4 outside bands, priorraw5,
normalized0 for both poses. Flat15,999: raw10 for both, normalized0 for both.
Independent NumPy calculation agrees. Thus normalization accounts for these
particular individual-point comparison violations; pose shift alone does not.
This does not measure observer error, establish computation delay, change any
admission decision or demonstrate improved driving. Prior pose remains a proxy;
rejected/weak/rim/body records are outside this primary statistic.

**Secondary historical check.** On41 old6.700–6.900s equivalent-mean samples,
raw and radial-R projection both violate the dominant ideal band8times.
At6.860s normalization only changes−78.173→−74.168µm. Thus the new individual-
contact normalization result does not explain away the original discrepancy;
that older record lacks1ms individual/prior-pose data. The secondary protocol
preceded its arithmetic and does not alter primary criteria.

**Decision.** The previous logs CAN investigate observable filtering/geometry/
clock effects, while missing CPU/transport timing remains unmeasurable here.
Keep current control unchanged. Clipping already occurs inside controller and
plant; a constraint-aware design would need the total feedback/feedforward/
preparation command and consistent reference priorities, not only a larger R.

Evidence: [diagnostic record](docs/iterations/2026-11-26/contact-clock-disentangling/README.md).

### I-49 — belt-speed capacity sweep completed, fixed LQR gains

**Question.** User proposes more belt-speed capacity to relieve the saturated
balance-demand case before choosing motor capability. Test the assumption in
simulation without simultaneously retuning the controller.

**Registered conditions.** Three fresh44s originalMarsfigure8 cases, phase+.90,
yaw45°, operatingcaps bothbelts .30/.60/.90m/s. Original.30 model/config/design
plant, gainlibrary andordinaryK fixed; overrideonly physical/mirror operating
bounds afterdesignconstruction. Torque limits/path/observer/locator/algorithm
unchanged. Incomingpreparation usesnewoperatingcap, so this is not finalclip-only.
152 origins and17 oldpresentationarchives preserved beforework.

**Criteria/scope.** Full original timederrors/settling, raw/referencelean,
all6turnovershoot/lag, localdeparture, old/newcapheldsaturation, torqueclipping,
slip/load andexactbaseline/gainparity. Provisional benefit/nonregression rules
registered beforeoutcomes. Idealbeltservo; no motor-load or hardwarecapability
validation. No defaultchanges, retuning oroutcome-basedretries. Tooling/source
checks pass; completed outcomes follow.

**Observed result.** All three44s nativecases complete withoutfall. .30baseline
reproduces all17commonhistorical arrays bit-for-bit; bank/ordinaryK/initial/ref
identities fixed. Raising .30→.60/.90 changes movingRMS50.486→52.521mm (+4.03%),
peak190.901→110.009mm, final190.191→49.231mm and peakrelativelean8.709→6.053°.
Firstlocal20mm departure6.860→6.850s. Neither raisedarm settles or passesall
route/turn/provisional gates. Turn4overshoot9.836→17.412mm; its signedlagguard
fails even though absolutephase mismatch improves. Preserve all tradeoffs.

**Unexpected equivalence.** .60/.90 saved motion/wrench/forces/loads identical,
but appliedbeltA differs9holds(45ms), max.600vs.834742m/s. Sevenholds loadedat
bothendpoints; .60boundwasactive. Calculatedslipdifferswhilebodymotiondoesnot,
consistentwithsliding/limitedcontactresponse, notuniquelyproven by5mslogs.
More speed alone is insufficient; no motor chosen or default changed.

**Checks/record.** Nine distinct targetedpure/integrationcontracts, repeated
integrationenv notadditive. Independent raw/numeric/scopechecks pass. Wrong-key
QA adapter and renderer syntax drafts retained/corrected withoutphysicsreruns.
No existing runtime/config source edits, retuning or extra trajectory runs.

Evidence: [registration and scope](docs/iterations/2026-11-26/belt-capacity-sweep/README.md).

### I-50 — saved-log deviation and incoming-belt handoff investigation

2026-11-26. **Registered; analysis in progress, no new physics or runtime changes.**

Investigate I-49's large departure, the user's 18 s playback cue (recorded
32 s), and what incoming-drive synchronization actually guarantees. Preserve
all three native capacity histories. Distinguish timed/local/final-goal error,
command-origin arithmetic and physical-cause hypotheses. Audit actual blends,
loaded-patch cutoff, caps and kinematics without rerunning the controller.

Evidence and fixed windows: [I-50 registration](docs/iterations/2026-11-26/belt-handoff-investigation/README.md).

**Completed saved-data/source audit.** Playback 18 s is recorded 32 s. During
baseline shell/belt alternation, the belt-B → shell-B switch at 31.650 s
produces a nearly singular rolling matrix: axes 0.057775° apart, normalized
condition 3850.507. Exact private kinematics reconstruct saved references
+488.601/−1760.525 rad/s. Joint-speed LQR feedback produces requested shaft/
shell-B torques +111.389/−141.067 N m, clipped to +1.5/−0.6 N m. Preparation
is zero there. This is a reference/feedback failure during handoff, not proof
that all motion errors have this cause.

The raised arms provide another mechanism: at 32.170 s, estimated belt-B load
share switches 0→1, preparation weight 1→0 and belt command
−0.012112→−0.303361 m/s (LQR −0.319806 + rolling +0.016445). Physical slip
was low before the jump and rises at the next endpoint; at 32.190 s the
command changes −0.451307→0 during return to shell support. Existing preview
prepares incoming no-slip velocity, but loaded feedback does not guarantee
continuous handoff. Outgoing velocity is diagnostic, outside the target equation.

**Separate late drift remains unresolved.** The baseline peak at 43.985 s,
190.901 mm, is real local path departure. Its continuous late departure crosses
20 mm at 38.640 s and 50 mm at 40.625 s before late handoff. Evaluated and
estimated support both identify shell B, with accurate normal, well-conditioned
allocation and unsaturated commands at these samples. The raised peak at
39.630 s, 110.009 mm timed / 108.537 mm local, also has correct shell-B support
and unsaturated commands. Saved arithmetic does not uniquely identify the
physical cause of the entire late excursion. Earlier I-42 interventions prevent
blaming the early departure on support misassignment alone. Keep these event
histories distinct.

**Decision/checks.** No physics, controller or observer execution and no runtime/
default edits. Independent saved arithmetic, kinematic/source and interpretation
checks pass; a quarter-speed original-state replay shows support, preparation
and command overlays. Protect 156 prior origins and 18 archives. Audit setup/
syntax and renderer-footer failures are retained before corrected stages.
Next test reference feasibility and command continuity as separate candidates;
late unsaturated drift needs its own model/feedback audit. Do not adopt previously
failed uniform damping or claim a controller improvement from this investigation.

### I-51 — reference-feasibility and handoff-continuity isolation

2026-11-26. **Registered; implementation/execution pending.**

The user asks if I-49's late drift was intentionally allowed by allocation,
and requests the I-50 follow-up investigations. The active baseline was plain
least squares with no feasible motion-reference relaxation; original XY targets
remain. Investigate other allocation/feedback causes without mislabeling error
as a deliberate allowance.

Register four fresh original 44 s Mars figure-eight arms: baseline/reference
guard at 0.30 m/s, baseline/handoff guard at 0.60 m/s. Keep original design,
observer, targets and operating-cap interface. Reference guard uses existing
20 rad/s and 100 rad/s² assumptions only on joint-rate references; handoff guard
uses previous applied belt input and 3 m/s² only during observer-load crossings.
No combined candidate, outcome tuning or runtime/default edits. Preserve all
native and modified commands and the 159 captured origins / 19 prior archives.

Mechanistic contracts and whole-route/turn/lean comparisons are distinct; late
unsaturated drift gets a separate saved-data model/feedback audit. Full scope:
[I-51 registration](docs/iterations/2026-11-26/allocation-handoff-isolation/README.md).

**Additional registered diagnostic.** Saved late-window algebra establishes
unchanged XY/body targets, negligible LS residual and low contact slip, but
joint-rate tracking error supplies much of the drift velocity. World-Z versus
normal-relative gain phase differs 7.83° at 41 s. Register one separately
captured `phase_late030` case: identical original history before 38 s, then
only normal-relative phase scheduling through 44 s. Keep the locked four-arm
protocol untouched; require exact common-field parity before the switch.
Earlier global scheduling regressions preclude treating this as a known fix.
Maximum five native cases; no outcome tuning or automatic adoption.

**Completed outcomes.** All five fresh cases finish 44 s without falling.
The two primary baselines reproduce all 41 common I-49 precision fields
byte-for-byte. Independent native QA reconstructs the guards exactly and
confirms actual prior applied input, reference/design identities and truth guards.

The 0.30 reference guard changes moving RMS 50.486→44.213 mm, peak
190.901→97.186 mm, final 190.191→32.687 mm and peak relative lean
8.709→6.346°. It modifies 53 held samples / 265 ms from 6.700 s. In its own
history native references never reach the 20 rad/s box; the active intervention
is reference slew limiting at 100 rad/s². It is not an isolated replay of the
old 31.650 s singularity. Turn-four overshoot worsens by 11.468 mm and
settling/route/turn guards fail. Preserve signed versus absolute lag distinctions.

The 0.60 handoff guard improves moving RMS 52.521→42.056 mm and final error
49.231→15.575 mm, but peak relative lean worsens 6.053→11.683°. Its 496
modified holds / 2.480 s obey the 3 m/s² active-episode bound. Mechanistic
smoothness is not balance qualification; its turn/settling gates also fail.

The late phase diagnostic matches 47 common fields across all 7,600 samples
before 38 s and the physical/observer state at the switch. Only scheduling
changes then. Final error improves 190.191→53.993 mm; late 38–44 s RMS
84.652→56.707 mm. Moving RMS is essentially unchanged, 50.486→50.495 mm.
This establishes an effect of scheduling in this episode, not a general fix
or approval of a hardcoded time gate. Prior global scheduling failures remain.

**Hypothesis and decision.** Baseline targets were never deliberately relaxed;
late LS residual and slip were negligible. Continued joint-rate error and
platform rotation explain the velocity mismatch kinematically; soft LQR state
objectives and phase scheduling remain distinct from hard target tracking.
Keep defaults unchanged, preserve the useful reference-slew candidate, reject
adopting broad belt-transfer slew as balance-safe, and investigate consistent
contact-relative scheduling before a combined policy. No broader trajectory
runs after failed candidate screens. Full reports, movies and retained setup
failures are linked in the I-51 record above.

### I-52 — whole-run scheduling × joint-reference tracking across configurations

2026-11-26. **Registered; native outcomes pending.**

The user authorizes the I-51 next step. Register 12 fresh original 44 s Mars
figure-eight runs: phases −1.00/+0.30/+0.90, each baseline B, exact I-51
reference guard R, whole-run estimated-normal phase N, and both NR. All caps
remain 0.30 m/s; no time gating, new weights, belt-transfer guard, new estimator
or runtime/default edits. Preserve 163 prior origins and 20 older archives.

The phase flag changes lookup in a flat gain bank, not complete terrain-frame
LQR design. Ordinary local design/initial physical state identities are scoped
within each starting phase; initial scheduled K can differ by the phase factor.
Report every per-phase paired/factorial contrast, both native-target and
used-target joint-rate tracking, original route/turn/lean/settling checks and
all unfavorable outcomes. No pooled average or mechanistic bounds alone can
qualify a policy. Source consistency and historical-evidence audit accompany
the experiment. [Registration](docs/iterations/2026-11-26/contact-scheduling-joint-tracking/README.md).

**Historical correction before new outcomes.** The recovered old MuJoCo
normal-phase comparison improves cost by 3.7168% (2.7456547→2.6436046), with
zero falls in 14 runs per setting, but misses its 5% adoption margin. Previous
broad wording about global scheduling regressions is not supported by this
recovered comparison. A legacy Mars-falls comment has no recovered referenced
run folder and is not a quantified result. Preserve the old I-51 record/archive
unchanged and carry this correction forward. Exact old tuning JSON and the
distinct current explanatory source are captured in the I-52 source audit.

**Technical attempt retained.** Original `m100_N` exits 139 without usable
rollout/summary or saved command rows. Preserve its empty log, provenance,
sources and flat-model workspace; exact native fault site remains unknown.
Register one identical-source/parameter retry, run serially in a fresh output
root with Python fault tracing. Accept its physical outcome without retuning.
Keep this extra technical process attempt separate from the 12 policy cells,
and bind an explicit case-path resolver in a new analysis source stage.

**Native execution complete.** Eleven original processes and the one registered
identical-policy serial retry finish all 44 s / 8,801 observed calls without
falling. Keep thirteen process attempts (one unscorable native crash) distinct
from twelve complete policy cells. The original crash site remains unknown;
no claim of a controller fix or simulator root cause follows from retry success.
Outcome reduction and independent checks use the explicit preserved resolver.

**Analyzed outcome.** N lowers moving RMS at every start: −1.00
51.080→39.195 mm, +0.30 56.963→53.936 mm, +0.90 50.486→43.284 mm.
It is not a universal nonregression: at +0.30 peak error rises 154.280→192.143 mm
and relative lean rises 9.484→10.706°. At −1.00 N settles and passes original
route gates, but turn-two overshoot increases 9.532 mm and turn checks fail.

R improves RMS at +0.30/+0.90, but worsens −1.00 RMS 51.080→76.789 mm,
peak 116.256→306.794 mm and relative lean 7.399→13.196°. Only 55 held samples
are modified there; the speed ceiling never binds. Moving actual-minus-used
joint-rate vector RMS worsens 3.458→5.116 rad/s, so the regression is real
motion/balance behavior, not an easier-target scoring artifact.

NR at +0.90 improves final error 190.191→9.527 mm and passes original settling
and route gates. It still worsens four turn overshoots; turn-two overshoot
increases 23.463 mm. NR also settles at +0.30 but fails original route gates;
at −1.00 it is worse than N alone. Joint-reference/scheduling benefits are
configuration-dependent and not additive. All nine full candidate-per-phase
screens fail; no variant qualifies across three starts. Keep every signed and
absolute lag value, all 72 events, and both native/used reference errors.

**Checks/decision.** Both known +0.90 B/R cases reproduce all 47 I-51 common
precision fields exactly. Independent raw/source/phase/guard/held-gain checks
and independent metrics/screens match. Assertion totals are evidence QA, not
additional simulations or full repository tests. Keep runtime/config/defaults
unchanged. N is the lead experimental scheduling candidate; the fixed reference
slew guard is not safe to enable universally. Preserve NR +0.90 as a useful
recovery demonstration, not a general fix. Next investigate turn-specific
reference/feedback consistency and full contact geometry; no new weight scan,
time gate, controller or extra trajectory cases were added after outcomes.

### I-53 — teammate publication and visible acceleration-burst audit

2026-11-26. **Analyzed and validated; user requests repository push.**

The user questions the visual improvement and identifies the −1.00 R burst
near playback 10 s. Exact clock mapping is recorded 32 s. Saved-data analysis
of all four arms over 28–36 s confirms R reaches 1.025 m/s at 32.305 s. N
peaks at 0.263 m/s and has lower 50 ms acceleration RMS, but retains transients.

At 32.250 s, evaluated and inferred belt-B → shell-B transfer changes shell-B
request −0.092→−7.719 N m, clipped at −0.600. LQR gain-change contribution
−7.602 N m dominates error-change −0.011 N m; prior lean error is 13.17°.
Reference bounds hold, and the current guard modification actually softens
demand by +0.098 N m on the frozen state. This identifies an abrupt scheduled
feedback request acting on a bad entering state with saturation, not unique
physical causation or an actual acceleration-bound violation. No new Gazebo
campaign/control change; preserve the R regression and N's remaining twitches.

Prepare a teammate guide, study-PDF links, selected overview/slow-event media,
exact event subset, complete existing code/tests/iteration evidence and a
~65 MiB hash-bound native-run workspace overlay. Restoration refuses changed
files and unsafe targets; fresh-campaign preparation starts no physics and
does not claim the old retry history. Full original raw datasets/large ZIPs
remain local, with scope explicit. Unrelated firmware/ESP32 work stays outside
publication.

Existing suite: 579 passed / 6 skipped. Final new workspace suite: 21 passed
separately, not 17+21. Preserve earlier adversarial test failures/source versions,
source/data hashes and zero-write verification of 118 original files. Restore
test-only 0.36 formatting churn in the initially clean generated report.
Capture 168 older origins and 21 older archives. Controller defaults remain
unchanged. [Handoff and evidence](docs/iterations/2026-11-26/teammate-handoff/README.md).

### I-54 — acceleration, entering reference motion and sustained platform spin

2026-11-26. **Saved-data analysis completed; no live controller/default change.**

The user asks for causes before another fix and identifies spinning after
I-52's −1.00 R burst. Rotation is actual platform heading: world-vertical
angular velocity is already 3.739 rad/s before the 32.250 s support change,
peaks at 6.635 rad/s at 32.290 s, and the platform makes 2.748 further turns
through 44 s. Its rate remains 1.161 rad/s at 42 s with zero XY reference.
Frame/projection validity, relative joint spin and current/prior holds are
separated. Other arms have different entering histories, not matched states.

Exact cached-gain reconstruction matches all loaded rows in all four arms.
The shell-B request jump splits into −7.429 N m from support-share change,
−0.172 from phase change and −0.011 from changing error. Both solver endpoint
and estimated support change together. A frozen old/new gain blend cannot
meet all five existing command caps at this state; that is algebra, not a
tested controller. Earlier guard changes first alter B/R commands on the
same state at 10.930 s; the 55 modified holds and 13 clusters are retained.

The entering relative-error rise substantially includes desired-attitude
motion. Over 31.400–31.745 s, desired up moves 15.621° while actual absolute
tilt decreases 6.042→2.709°; relative error grows 1.715→9.848°. Local guard
activation follows at 31.745 s. Normal-derived target motion, zero angular
velocity reference, belt preparation/cap and flat-bank interpolation are
separate candidate contributors; the initial growth cannot be attributed
solely to that local clamp. At the later 13.166° relative error, absolute tilt
is 6.171°. This qualifies any impression that the platform fell 13° from vertical.

Using saved state and verified mirror/SDF inertias, 32.250–32.275 s changes
platform/carrier vertical angular momentum +0.022915 kg m²/s versus shells
−0.021530; total changes +0.001385. Near-vertical shell axes and known motor
reaction support a substantial exchange contribution. Net-small total
momentum change does not uniquely separate opposing individual contact/joint
impulses. Dedicated heading commands are zero; native angular-rate feedback
remains active and later reverses torque. The episode is driven/oscillatory,
with slower continuing rotation afterward, not an undamped constant-rate coast.

Preserve registered saved-array/kinematic calculations, compact reports,
plots and checks. Mechanics stage01's snapshot-axis alias is retained and
corrected separately; computed momentum values were unaffected. Whole-route
causal attribution remains open because 1 ms impulse histories and matched
interventions are absent. Propose an identical-prefix, short-window diagnostic
before a fix. No new trajectory or full repo-test run; evidence QA is not
additional robot trials. [Record and evidence](docs/iterations/2026-11-26/acceleration-spin-cause/README.md).

### I-55 — identical-prefix motor and attitude-reference interventions

2026-11-26. **Four short native diagnostics completed; no default adopted.**

User authorizes the proposed causal investigation. Register native batch,
native 1 ms-read, zero-only-free-shell-A torque [32.250,32.275), and held-only
attitude target [31.580,31.745), all with original R settings/path/limits and
32.500 s diagnostic horizon. Preserve the original 44 s job metadata separately
from the shortened actual execution. No branch restores hidden solver history;
each replays the full original initialization and prefix in a fresh process.

Both native cases reproduce all 56 original precision fields at all 6,501
samples exactly; their 14 sidecar fields and selected numerical histories also
match. The 1 ms recorder preserves five-step command holds, captures raw states
before/after and all contacts, and executes no extra controller/observer call.
Original runtime/config/plugin/gains remain unchanged. The two intervention
prefixes and direct hook scopes pass their registered gates.

At 32.250 s both motor-test states have world yaw rate 3.825019 rad/s.
After the first hold it is 4.315864 native versus 4.045030 with only A zeroed:
the yaw-rate increase falls 55.2%. The other four held inputs are identical
during that first hold, and A carries zero exported force throughout all
25 affected 1 ms steps. The paired first-hold momentum changes are almost
entirely opposite A/base exchange. By 32.275 rates are 5.992068 versus
4.829581 rad/s, including later normal feedback. After release rates nearly
reconverge and planar speed at 32.305 is slightly worse (1.039 vs1.025 m/s).
This confirms a local actuator contribution, not a useful disabling policy.

At the 31.745 s attitude endpoint before release acts, yaw rate decreases
3.132654→1.872042 rad/s, but absolute tilt rises 2.709→4.899° and error to
the same untreated desired up worsens 9.848→15.932°. Error to the easier held
target is only 0.495°. Current branch-native target error is 10.624°; keep
all three targets distinct. Native reference release generates another
transient, retained separately. Moving balance reference affects real motion,
but freezing it sacrifices required tracking and is not adopted.

Versioned DART/physics source binds force=impulse/dt and current-step
publication; there is no supported one-step force shift. Actual solver
geometry precedes position integration, so origin sensitivities remain.
Native 25 ms complete-system yaw closure passes at 5.34% residual; native
55 ms fails at 11.80%. Retain the failed budget and linear residuals without
sign/time/threshold adjustments. Causal actuator evidence remains valid;
the complete physical force accounting is not uniquely closed.

A post-primary descriptive contact follow-up confirms a physical geometric
swing: over 69 endpoints from 31.405–31.745 s, actual force-weighted radial/
equivalent-wrench directions change 17.826/17.825° versus 16.031° estimated.
Interval equivalent-normal differences are 2.137° RMS/5.070° max; this is not
proof of an exact estimator-delay cause. Two final 1 ms samples have zero
force but all full 5 ms intervals carry load. The first analysis's always-
loaded assertion failure is preserved; its successor retains missing normals
explicitly. Canonical causal endpoints/gates are unchanged. This supports
prioritizing feasible control through genuine contact changes while retaining
estimation limits.

Validation includes 14 pure fake-recorder contracts, nine separate pure math
fixtures, and 53 independent saved-data assertions. These are separate QA
scopes, not extra simulator trials or a full repository-suite run. Retain the
initial floating-boundary fixture failure/correction and the independent
review's first incomplete input declaration, followed by corrected registration
and unchanged numerical results. Earlier repeated check counts are not additive.
Preserve compact source/protocol/report/plots plus exact 1 ms data and exact
5 ms event subsets. Next target is feasible continuous balance/drive handoff
with momentum and total-command limits, not blanket torque removal/reference
holding. [Record and evidence](docs/iterations/2026-11-26/causal-replay/README.md).

## I-56 — bounded total-command handoff / 2026-11-26 / run, rejected

Question: after I-55 confirmed an unloaded-shell yaw contribution and the cost
of freezing balance targets, can a continuous feasible command handoff reduce
rotation without compromising the native LQR's balance and trajectory response?
Implement two new opt-in modules plus a result-owned adapter; original runtime,
observer, reference generator, preparation, gain bank and defaults are unchanged.
Use current simulated state and observer-derived contacts only. A private soft
contact model supplies a 20 ms differential input-response matrix. Stage one
minimizes transverse body angular-response discrepancy relative to the clipped
native command within total amplitude and actual previous input slew boxes;
stage two preserves that attained response while trading travel, yaw, unloaded
relative shell momentum, readiness/native proximity, change and effort.
Command slew assumptions are [60, 60, 60 N m/s, 6, 6 m/s²]; these do not bound
actual robot acceleration. The response equality is local, not a stability or
friction-feasibility proof, and no future contact onset is predicted.

Freeze source/protocol/settings before outcomes at base cbaf7d4. Compare against
native B, not rejected R: same 44 s Mars figure-eight, shaft −1 rad, yaw 45°,
caps [1.5,.6,.6 N m,.3,.3 m/s]. Three fresh serial jobs B, A (yaw/momentum
weights zero), H (full) all complete. B reproduces 56 historical precision
fields exactly. Registered yaw benefit and full-route nonregression gates
control whether +.3/+.9 pairs run; no automatic promotion or retuning.

The full candidate fails: peak XY error 116.26→136.16 mm, final 42.65→76.72 mm,
absolute tilt 13.72→18.96°, raw-reference lean 7.40→13.85°. Moving RMS changes
51.08→55.14 mm. The ablation's final error improves to 15.47 mm, but peak error
rises to 183.97 mm and raw-reference lean 13.43°. Neither favorable endpoint nor
bounded commands supports adoption. Stop conditional broader experiments and
retain all three histories. Canonical detailed metrics/media are in the record.

Preserve the initial six-component surface-velocity assignment setup error and
its translational-slice correction. One same-state I-55 unloaded-shell torque
sensitivity matches first-5-ms yaw response within 0.377%; loaded-contact response
is not validated by that single check. A new readiness fixture fails under the
original excessive soft change cost (belt reaches 0.20598 m/s in 120 ms toward 0.30).
Normalize the soft cost by input bounds while retaining the hard slew box; the
corrected fixture reaches ≥0.297. Preserve both exact source versions before
physics. Final focused tests are 21 model + 20 allocator = 41 unique; nine separate
read-only preflight contracts, not a full repository suite. Older synthetic
review counts/subsets/replays are nonadditive and apply to superseded source.

Decision: rejected for default use. Test local-model fidelity and quantify
the balance-response loss imposed by rate bounds before another controller
variant; do not blame these regressions on estimator delay without evidence.
[Record, evidence and reproduction](docs/iterations/2026-11-26/constrained-handoff/README.md).

## I-57 — loaded-contact response validation / 2026-11-26 / analyzed, retained

Question: does the frozen I-56 response model predict matched-state physical
input effects, or did its loaded-contact approximation mislead allocation?
Keep runtime/model/controller defaults unchanged at source revision 75c9549.
Select prior H states 4.855 s (early shell B) and 35.925 s (late belt B) before
new perturbations. Reconstruct the original observer-derived patch records and
both 5/20 ms response matrices exactly; seal all predictions before physics.

Register 30 fresh serial Gazebo processes, 15 per state: saved continuation;
held native, governed, midpoint and duplicate governed; five governed-centered
input columns at full/half feasible steps. Every process replays all original
applied inputs from initialization and byte-checks every 5 ms prefix state,
clock and actual previous command. No saved-pose branch reset or live observer/
controller update. Native/midpoint are explicitly amplitude-only diagnostic
counterfactuals, possibly outside the candidate's optional first-step slew box.
Keep original run(5) holds and log 0/5/10/15/20 ms endpoints/contacts. Compare
angular vectors in world/common initial frame, not different moving body frames.

Both continuation pilots pass exactly, including all four post-anchor states.
The early state's 15 branches complete and duplicate exactly. Every resolved
loaded response passes its coarse registered screen; observed native-to-governed
20 ms planar change [-.002860729,+.000430672] m/s matches modeled
[-.002823642,+.000421307] to 1.322% vector error. Removing the contact penalty
predicts the opposite planar direction (236.7% error). Yaw error is 0.091%;
transverse change .000203 rad/s is below the .002 resolution floor, compatible
with a predicted nullspace but not a directional-accuracy claim. Half/full
column responses are nearly linear; zero unloaded-belt responses remain
unresolved, not positive directional tests. No endpoint support-mode changes
occur in this early set. These local results do not identify the whole-route
drift cause. All 30 branches ultimately complete; every prefix, continuation
and duplicate control is exact. Late native-to-governed 20 ms errors are
1.351% planar, 1.204% transverse and 1.988% world yaw; the large transverse
change is real: predicted 3.741 versus observed 3.783 rad/s. Prior shaft torque
+1.197503 N m and the optional 60 N m/s rate bound force +0.897503, while the
clipped native request is -1.5. The first feasible command remains opposite
the native request; a complete reversal needs at least 44.96 ms at that rate.
This confirms a local physical cost of the assumed rate bound, not the cause
of the entire trajectory or proof of a new controller fix.

Final loaded scores: 118 pass, 165 unresolved, five fail. The five are small
late 20 ms couplings: shell-A/B torque planar full probes have 73.26% error
on ~0.55 mm/s observed effects; half probes cross the 0.2 mm/s resolution
floor; belt-B full yaw crosses the 0.002 rad/s floor. Preserve failures without
widening thresholds. All 25 predicted-small transverse checks are quiet;
full/half groups give 67 passes, 77 unresolved and no failed linearity checks.
These correlated scores are not independent experiments. No endpoint support
change is observed; this does not validate contact transfers or multicontact.

Separate post-primary exploratory analysis identifies the yaw-cost baseline
assumption. At the late held-command 20 ms endpoint, current+Gdelta predicts
-0.00584 rad/s versus actual governed +0.76183; omitted native future change
is +0.79683, paired response error only -0.02917. A frozen affine forecast
gives +0.73614 there. A further one-step audit reconstructs all 8,800 original
H intervals: affine RMS improves in every group, including planar
0.019260→0.008616 m/s and world yaw 0.096866→0.008064 rad/s, but large tails
and occasional worse component errors remain. Exact current state and actual
applied input are supplied every step; this is not a multistep forecast or
cost/controller validation. No model fitting, gate changes or new physics in
these exploratory analyses.

Preserve eight pure replay contracts and eight separate arithmetic checks plus
a fabricated end-to-end schema fixture; these are not a full repo suite or
extra physical trials. The first synthetic figure's clipped annotation is
retained; the later freeze changes only that label, with numerical rules fixed.
Raw 5 ms contact endpoints cannot certify within-hold contact continuity. Coarse
thresholds are engineering assumptions, not calibrated model confidence.
Portable standalone NumPy replay reproduces every loaded/free score and
linearity metric plus direct endpoint controls; full pre-anchor parity remains
separate recorded certification. Independent formulas agree with final results.
No runtime/default changes. Decision: preserve native LQR; next isolate balance
priority above optional smoothing while retaining amplitude caps, with auxiliary
yaw/momentum disabled first. Investigate the cost's velocity baseline separately.
Neither proposed controller change is executed in I-57.
[Experiment record](docs/iterations/2026-11-26/loaded-contact-validation/README.md).

## I-58 — balance priority before optional smoothing / 2026-11-26 / analyzed, experimental

Question: does removing I-56 A's hard command-rate feasibility box, while
retaining its exact soft objective and zero yaw/momentum weights, restore native
balance response without a whole-route regression? Add only an opt-in allocator
module/tests plus result-owned harness/analysis; existing runtime files, observer,
model, raw references, gain bank and defaults remain unchanged at base d19cacb.
P retains hard total amplitude caps [1.5, .6, .6 N m, .3, .3 m/s] and exact clipped-
native G20 body-x/y response; previous command enters soft smoothing. Old 60/6
rates are diagnostic only. Row-normalized equality and verified native fallback
are numerical protections; the equality is not a stability/friction guarantee.

Freeze 7dfe9c9 protocol/68 sources before new physics. Initial fresh serial B/A/P
are same 44 s Mars figure-eight, shaft -1 rad, yaw 45°. B/A must reproduce all shared historical
precision fields byte-for-byte. Primary benefit is total first+secondary modeled
priority restoration, max≤1e-8 and held RMS ≤10% old A with nontrivial old A loss.
Retain native B tracking/attitude/turn/settling nonregression, 5% late yaw/heading
tolerances and added full speed/50 ms 3D acceleration guards. Continuity RMS/p99/max
is fixed secondary information, not an alternative benefit chosen after results.
Only all-gate lead success permits four +.3/+.9 B/P runs; no default promotion.

Pre-execution verification: 31 new allocator tests; 72 combined passes include the
same 41 existing tests, not additional counts. Sixteen separate runner/adapter
contracts and eight saved-metric contracts pass. Initial ROS pytest-plugin
collection failure is retained, then autoload disabled. An unexecuted metric
draft's missing-short-window review issue is corrected before freezing. Thirty
independent synthetic comparisons agree with old A when its rate box is inactive.
Static same-state I-57 regression restores late shaft -1.5 versus A +.897503 and
modeled loss 3.7405 rad/s→numerical zero; this is not a new physical paired trial.

All seven fresh jobs complete 44 s. Lead B/A reproduce all 59 shared historical
precision fields byte-for-byte; additional B controls reproduce all 56 shared
fields. Initial P passes all 26 gates, then the four conditional runs execute
unchanged. Lead moving RMS improves 51.08→33.43 mm, peak 116.26→72.16 mm,
final 42.65→6.29 mm and late yaw peak 2.443→1.349 rad/s. However its 50 ms
3D acceleration peak increases 8.078→8.955 m/s², narrowly inside the fixed
8.985 allowance. It still rotates at the goal and fails actual settling.

Broader results fail the full screen. At +.30, moving RMS 56.96→54.37 mm
improves slightly but final error 20.82→52.62 mm and turn-six overshoot
+12.903 mm fail. At +.90, RMS 50.49→48.37 mm and final 190.19→63.85 mm
improve, but yaw peak 1.835→3.084 rad/s, speed peak .319→.502 m/s, and turn
three/four overshoot +65.644/+26.167 mm fail. All P amplitude/equality gates
pass, max priority discrepancy≤9.991e-16, zero fallback and reduced command-
step RMS at every start. None of the seven runs passes actual final settling.
Numerical priority restoration and favorable average tracking do not establish
robust closed-loop improvement. Keep native LQR selected; no retuning/adoption.

A separately registered post-primary goal-hold audit reads fixed 41–44 s for all
six B/P runs, without new physics. +.30 P moves outward after 41.54 s then nearly
stalls 52.6 mm away; +.90 P still moves away at 44 s (mean final-half-second radial
velocity -20.09 mm/s), despite its smaller endpoint error than B. Last-half-second
modeled allocator radial adjustments are tiny/below prior model resolution;
no native clipping/rate/label issue alone explains that interval. +.30 support
disagreement begins after the outward trend. This does not establish a unique
cause or clear earlier state-history effects. Next diagnostic target is native
goal-hold pose/velocity/drive references at actual P states and turn response.

Frozen-source pure NumPy replay and independent formulas reproduce every final
metric/gate; full-rate projections, both initial/final reports, fixed videos for
all three starts and scientific plots are retained. Completion and initial
extension eligibility remain distinct from final all-phase acceptance (false).
[Record](docs/iterations/2026-11-26/balance-priority/README.md).

## I-59 / 2026-11-26 / analyzed — retained startup-gain audit

Question: do phase-specific ordinary LQR settings retained at startup materially
explain why the three initial phases produce different trajectories? Source
inspection alone only establishes a possible path: current terrain feedback
overwrites its shaft row with the ordinary local design's row.

Freeze protocol, sources and 30 input-file hashes before numerical outcomes.
Use all six I-58 B/P traces, three starts -1/+0.3/+0.9 rad, 8,801 saved states
each: saved Gazebo/DART Mars figure-eight, yaw 45°, caps [1.5,.6,.6 N m,.3,.3 m/s],
source base 4ce407c with exact input/source hashes. Zero new Gazebo physics runs.
At identical stored state, observer contacts,
transformed error, references and history, swap only shaft row zero. Keep
scheduled rows 1–4, feedforward, preparation targets/weights, heading and fade
fixed. Trim-only and row+trim are separate secondary diagnostics. Propagate
changes through dependent preparation/fade stages, then original native clipping.
For P recordings this is a native-policy shadow, not a reoptimized final P input.
Full/moving/goal and three event windows, 1e-10 numerical closure, absolute
0.001 N m/0.0001 m/s and cap-normalized .001 resolutions are preregistered.

All rows/trims are constant within traces and same-phase B/P coefficients are
byte-exact. Across starts, largest shaft-row coefficient difference is
5.6831e-8 and equilibrium trim difference 5.0397e-13 N m. Maximum row-only
unfaded shaft-command effect across every state/anchor is 2.52744e-8 N m;
shaft synchronization is zero, fade ≤1 and clipping cannot enlarge this bound.
Full native reconstruction confirms only negligible effects under both fixed
resolutions; maximum native-clipped row-only effect is 1.93331e-9 N m and all
material counts are zero. Independent arithmetic agrees; zero intervention reproduces native
request/applied bytes. No trajectory benefit or stability claim follows.

This is a useful null result and corrects the earlier practical attribution:
the startup design selection exists in source, but its retained shaft row/trim
does not materially change commands at these recorded states. Do not change it
as the next fix on this evidence. Initial physical configuration, current
support scheduling and evolving state/reference history remain different;
the first divergence among those paths is the next proposed target. Native
LQR/observer/feedforward/preparation remain selected. Earlier mixed I-58 results
and all-phase rejection remain unchanged. Source-filename/Python-path setup
corrections and a source-line citation erratum are retained without runtime edits.

[Record, scientific plots and portable replay](docs/iterations/2026-11-26/startup-anchor-audit/README.md).

## I-60 / 2026-11-27 / analyzed — measured-velocity contact ranking, shadow only

Question: can the user's measured-velocity idea improve contact inference beyond
the momentum-observer/geometry locator? Add opt-in contact_hypotheses.py and
meaningful tests. Existing LQR, observer, feedforward, preview, references, gains,
limits and defaults remain unchanged. Source base 24f722e; zero new Gazebo
physics and no compensating commands.

Freeze protocol, old/new source and historical inputs before arithmetic, with
independent blind review. Use all 26,403 I-58 native B states: Gazebo/DART Mars
figure-eight, 44 s, shaft -1/+0.3/+0.9 rad, yaw 45°, caps
[1.5,.6,.6 N m,.3,.3 m/s]. Inputs are exact simulated q/qdot, prior held ideal
belt speeds, observer wrench and robot geometry. The observer intrinsic normal
bounds a 10° candidate cone; no desired/new command, terrain truth or future
state enters ranking. This is observer-conditioned inference, not an independent
replacement for the observer.

Seventeen normal seeds and six patch/rim kinds form 102 candidate slots. Valid
points satisfy geometry, cone and 1 N compression. Four family scores compare
geometry (G), geometry+wrench (WG), geometry+velocity (VG) and all terms (F).
Scales are 10°, .02 m/s and R*norm(force). Family minima use complete candidates.
Acceptance requires >=2 families, motion availability >=.02 m/s, margin >=.25,
residual <=.02 m/s and residual contrast >=.01 m/s. No smoothing or calibrated
probability. All three feature/rank outputs are sealed before truth is read.
28 selected core tests pass (22 new + six existing); seven separate evaluator
contracts pass. Earlier 19/27 core runs overlap and are not additive.

Primary [1,41) has 23,423 dominant-support eligible states: >=1 N total and
>=90% one family, not strict single physical contact. True-family candidate
coverage is 100%. Native/G/WG errors are 412 (1.759%); VG/F errors are 109
(.465%), 73.5% fewer. Per-start errors fall 51→11, 226→51 and 135→47; false
switches 17→13, 121→27 and 65→37. All 12 registered shadow gates pass. F accepts
6,902 states with 18 errors (.261%), versus 306 native errors on those same
states. Coverage is 86.60% of 7,970 ambiguous motion-eligible states, but 29.47%
of all primary eligible states. Stable ±10 ms truth subset improves 75→3 errors
in 21,983 states; last-1-ms versus filtered-5-ms clock qualifications remain.

Independent rank/evaluation/kinematic checks agree. VG/F raw labels are identical
at all 26,403 states, so the added moment score has no demonstrated label benefit.
Three primary accepted decisions differ; F accepts one additional error. Fixed
event inspection retains adverse cases: at -1 rad, 35.205 s, true/native support
is belt B, but a small velocity residual strongly favors wrong shell B. This is
model consistency, not proof of slip or a unique inverse.

A descriptive post-primary point check is registered before its arithmetic,
without changing scores/gates. Paired point RMS improves 3.134→2.672 mm, while
maximum discrepancy worsens 26.91→44.04 mm. Accepted maximum grows
23.76→29.84 mm; every phase's maximum worsens. Correct-family subset improves
both RMS and maximum, so enlarged extremes come from remaining wrong-family
choices. Radial-R proxies and dominant-patch means yield similar conclusions.
Independent source review corrects a terminology overstatement: logged counts
include only force >.05 N records. One resolved record does not prove one physical
point; weaker records still contribute to means. Erratum and original README
are preserved; frozen statistics/gates are unchanged. A plot-legend overlap is
corrected separately without changing data.

Decision: retain the useful shadow family-inference signal for further controlled
tests; no live adoption or tracking claim. Before compensation, investigate
bounded geometry changes and slip/ambiguous hypotheses. Existing drift, turning
and saturation issues remain open. Compact full-rate rank/evaluation/point
projections replay with NumPy; full banks/raw state/model assets remain local
and hash-bound.
[Record, plots and reproduction](docs/iterations/2026-11-27/velocity-contact-ranking/README.md).

## I-61 / 2026-11-27 / analyzed, rejected — joint-load consistency veto

Question: do the extra observer joint-load channels reject harmful I-60
overrides without losing useful velocity-based corrections? Source base 92fe995.
Keep all I-60 candidates, scores, accepted labels/points, native controller,
observer, references, gains, caps and defaults fixed. Add opt-in
contact_load_consistency.py and tests. No new Gazebo physics or live commands.

Register protocol, old/new source and 30 historical inputs before residual
arithmetic. Use three I-58 native B Mars figure-eight histories, all 26,403
states, 44 s, shaft -1/+0.3/+0.9 rad, yaw 45°, caps
[1.5,.6,.6 N m,.3,.3 m/s]. Predict J_point.T*F_observed at each frozen proposal;
rotate base angular rows into world, retain scalar joint rows. Primary veto is
all extra-joint mismatches <=.03 N m +.10*R*norm(F), R=.12 m. No force fit,
native-relative gate, rescoring, point cap or temporal smoothing. Force rows
repeat the supplied force, and shaft is largely redundant with net moment;
the main added identity cues are the two shell-joint rows.

All three feature/policy outputs are sealed before truth arrays. Compare native
N; I-60 accepted proposal else native A; and accepted+load-pass proposal else
native C. SAME-family point changes are included. Primary [1,41) has 23,423
dominant-support eligible states, >=1 N and >=90% one family, not strict single
contact. N/A/C errors are 412/124/153; per phase 51/14/16, 226/64/84 and
135/46/53. A's 124 is the guarded comparator, not raw I-60 F's 109.

The veto removes 46 of 6,902 proposals: 30 useful corrections lost, one harmful
override prevented, 15 label-neutral point fallbacks. Harmful overrides of
native-correct labels fall 6→5 (16.7% versus required 50%); useful retention is
264/294=89.796% (required 90%). Point RMS N/A/C is 3.134/2.757/2.807 mm;
maximum 26.91/29.84/29.84 mm. The old raw 44.04 mm I-60 outlier was already
rejected by I-60 acceptance and is not a benefit of this load veto.

Five of 13 fixed gates fail: harmful removal, useful retention, pooled C-vs-A,
+.3-rad C-vs-A and point maximum versus N. Conditional physical trial does not
run. Stable oracle-GEOMETRY compatibility passes 99.870/99.881/99.352%; this
uses observed total force and raw dominant-family mean point, not true full
generalized forces. Post-primary diagnosis finds ALL 30 lost useful corrections
outside ±10 ms stable truth, and all 30 also fail this oracle compatibility at
those frames. Shaft contributes 40/46 vetoes, shell A/B six each (overlap).
This points toward current-geometry/history/force-distribution limitations in
transfer, not proof that every observer channel or candidate point is wrong.

The -1-rad 35.205 s wrong shell-B proposal still passes (residuals about
[.173,-.000002,-.105] N m; tolerance.251). Correct shell-A at 7.875 s is vetoed
([.212,-.301,.272]; tolerance.266). Current fixed residual magnitude is not
selective enough; no post-result threshold tuning is performed. Native control
stays selected; I-60 remains a promising shadow signal, not a deployed estimator.

45 selected core tests pass (17 new + same 28 existing), with nine separate
evaluator contracts and seven replay-adapter contracts. Independent analytic
loads, all gate/policy flags and point metrics agree. Archive preserves an
unexecuted schema correction, fixture-alias failure/correction, and a final
reviewer receipt whose pre-truth wording was clarified (written 16 s after global
truth phase began, reviewer still outcome-blind; sources/check scripts already
frozen). Producer NumPy 1.26.4 gives whole-report exact replay; NumPy 1.21.5 gives
all arrays/window metrics/gates exact with five forensic norm scalars differing
<=3.56 e-15 mm. A validation-only whitelist reports those differences without
changing values or scientific gates; initial strict failure is retained.

Decision: reject this instantaneous hard veto; no integration or new physical
comparison. A time-consistent load/transfer model is the next proposed
diagnostic, rather than hiding failure with tuning. Compact full-rate replay,
plots and source/provenance are retained; large original arrays stay local.
[Record and reproduction](docs/iterations/2026-11-27/contact-load-consistency/README.md).

## I-62 — bounded tuning of the joint-load veto (2026-11-27)

Status: **implemented, replayed, analyzed, rejected for adoption**. The user
asked whether I-61's tolerance numbers could be tuned. Freeze I-60 proposals
and I-61 residuals; sweep shared a,b = 0,.005,...,.300 (3,721 pairs), with
explicit off/A control and original (.03,.10) benchmark. Direct comparison
defines zero tolerance without changing the runtime helper. No live controller
change or new physics. Use the same I-58 native Gazebo/DART Mars figure-eight
starts -1/+.3/+.9 rad, yaw 45°, caps [1.5,.6,.6 N m,.3,.3 m/s], 5 ms logs.

Register gates, source/input hashes and whole-start folds before arithmetic.
Primary [1,41), dominant support >=1 N and >=90% retains 23,423 states, all
with matched finite N/A/truth points. Before execution clarify the point mask
to actual A fallback rather than invalid declined raw proposals. Fit on two
starts, evaluate the third; qualification requires >=50% harmful removal,
>=90% useful retention, pooled errors <=A, per-phase error/harm limits,
RMS/p95 <=A, point maximum <=N, nonempty retention. Select fewest errors,
SSE, vetoes, then integer a,b; no qualified fit means failed selection and
off/A. All three episodes were examined previously: retrospective internal
assessment, no unseen-validation claim.

Every fold and the full-data fit has 0/3,721 qualified settings. Out-of-fold
fallback reproduces A's 124 errors; fitting fails. Best unrestricted pooled
witness (0,.15) has 123 errors, five harmful changes and 294 useful corrections,
RMS 2.752 mm, maximum 29.843 mm. This one-sample gain fails harm/point gates.
Best with >=50% harmful removal (0,.06) has 232 errors, three harmful changes,
183 useful corrections (62.24%). Best with point maximum <=N (.005,.075) has
221 errors, four harmful changes, 195 useful corrections. No grid pair meets
even harmful/useful gates together. N: 412 errors, maximum 26.908 mm;
A: 124/29.843 mm; old I-61 C: 153/29.843 mm.

An independent original-input grid evaluation checks all settings and folds.
A separate dominance audit shows rejecting the 29.843 mm m100 35.205 s point
forces at least 99 useful losses for any nonnegative shared affine tolerance
on these fixed inputs. Only six harmful changes exist, implying at least
217 errors; grid minimum 221 is tighter and separate. A supplementary 99-witness
exact-sign certificate confirms margins. It is explicitly post-result: first
execution preceded its own receipt, then identical source was sealed/replayed.
No broader estimator impossibility or unique physical cause is claimed.

Initial stage01 stopped at the I-61 benchmark: policies, families, distances
and counts exact, but batched/scalar SSE differed <=2.26e-10 mm² (RMS
<=5.33e-15 mm) due to NumPy indexing memory layout. Make candidate rows
contiguous, retain guard/gates/ranges/selection, seal corrected source before
canonical stage02. Benchmark differences are now zero; old C's 16/84/53 errors
are exact. Eleven synthetic contracts pass inclusive, including an 8,003-point
chunk-invariance check. Preserve the abandoned unexecuted guard-relaxation
draft and ROS plugin missing-lark collection failure; disable pytest autoload
for the final check. Independent arithmetic, portable replay and archive
receipts have separate scopes; no controller/full-suite test count is claimed.

Decision: keep native LQR, momentum observer, rolling/holding feedforward and
120 ms preparation selected; retain I-60 velocity ranking offline. Threshold
tuning alone cannot meet the demonstrated point/label tradeoff. Investigate
time-consistent transfer/load hypotheses before another hard veto. Preserve
failed attempts and descriptive near-misses for the presentation.
[Record, figure, protocol and reproduction](docs/iterations/2026-11-27/contact-load-tuning/README.md).

## I-63 — observable conditions for a dynamic load tolerance (2026-11-27)

Status: **implemented, replayed, analyzed; conditional stages stopped**. The
user proposed changing the tolerance with observable conditions. Keep the
native LQR, momentum observer, rolling/holding feedforward and 120 ms incoming
preparation unchanged. Use the three original I-58 Gazebo/DART Mars figure-eight
recordings, shaft -1/+.3/+.9 rad, yaw 45°, same command caps and 5 ms logs.
All episodes were previously inspected; assessment is retrospective.

Freeze one candidate-independent risk before arithmetic: u is the largest
observer interval-versus-filtered extra-joint change normalized by the old
.03 + .10 R norm(F) scale; s measures known shell/belt seam surface proximity
and adjacent backward rate using 12 mm/120 ms engineering scales. Combined
r=max(u,s), not a probability. No candidate/support identity, true contacts,
terrain, true slip or future samples enter inference. Before execution replace
axial distance with spherical arclength to avoid flagging the entire 4.35 mm
axial-depth cap as near a 12 mm seam window; retain the unexecuted design.

Root seals 334 input/source/model-asset files and eight scientific sources.
Generate all three 8,801-row feature artifacts privately without physics or
contact queries, then seal before truth evaluation. Primary [1,41) retains
23,423 dominant-support states and 6,902 A proposals; all have known risk.
Check exact dominance for tolerance a+bR norm(F)+c*r, all coefficients
nonnegative, before any fitting. Unknown risk would retain A for positive c;
c=0 preserves the old gate. The original 99 useful witnesses match case/time.

All six harmful overrides have r=.892–.959. Worst point m100 35.205 s has
u=.51934, s=r=.93760, so it also looks transition-risky. Useful-correction
median r=.97080 looks promising in aggregate, but the necessary 99-frame
subset has median .62673. Combined-risk dominance still forces all 99 useful
losses, versus six harmful opportunities: errors >=124+99-6=217 if point
maximum must return to N's 26.908 mm from A's 29.843 mm. The new risk
inequality minimum margin is .01574 N m; all 99 remain robust to the entire
registered +/-1e-4 numerical-risk envelope. The observer-only descriptive
bound forces 59 losses; it does not replace the primary rule.

The registered stop triggers. No 18-schedule fit, leave-one-start-out schedule
selection, new +.6-rad episode or live adoption runs. This excludes the fixed
combined-score nonnegative affine rule, not all dynamic thresholds or the
positive I-60 velocity idea. It does not prove a unique physical cause of
trajectory deviation. Next proposed diagnostic: matching candidate load
histories and observer filtering/timing rather than another instantaneous veto.

Twelve feature contracts and fifteen separate evaluator contracts pass;
neither is a new full controller suite. Independent loops/geometry/Fraction
audit matches counts, witness identities and decision; max score difference
2.71e-13. Producer replay and archive-isolated NumPy 1.21.5 replay against
1.26.4 regenerate 108 feature and 183 analysis arrays byte-exactly, scientific
JSON equal apart from version metadata. Keep original cached axes/5.3 MB
primitives; an unexecuted packing option is not used. Preserve 17 event windows,
protocol, sources, all phase/group statistics and certificates.

Additional I-62 provenance clarification: stage03 pytest redirected stdout
only; its empty log does not contain the ROS plugin error's original stderr.
The correction receipt records the failure; README now states that limitation.
[I-63 record, plots and reproduction](docs/iterations/2026-11-27/contact-condition-diagnostic/README.md).

## I-64 — matching predicted and observed load windows (2026-11-27)

Status: **implemented, replayed, analyzed; model improvement retained as a
diagnostic, contact veto rejected**. The user approved testing whether timing
consistency improves the contact-load check. Use the same three native I-58
Gazebo/DART Mars figure-eight logs, shaft -1/+.3/+.9 rad, yaw 45°, unchanged
caps/model. Native LQR, momentum observer, rolling/holding feedforward and
120 ms preparation stay selected. No new physics or threshold optimization.

Before numerical work seal 337 original input/model/source files, protocol
and eight scientific sources. Extract endpoint joint-force maps at original
I-61 F, native physical alternative and unprojected native-equivalent points.
Use raw interval force once, not an already filtered force. M0 is original
instantaneous H*filteredF; M1 is raw interval H*rawF; primary M2 uses the same
observer recurrence with one frozen-A predicted history and current branches;
M3 is native-equivalent history sensitivity only. Current candidates never
rewrite the past or feed back into the anchor. Seed observed joint load once,
exclude 200 ms warmup; invalid history/gaps reset. Full9 observer recurrence,
one-step scaled-raw identity and inherited/current decomposition are controls.
Endpoint geometry is an interval approximation, not true force/contact history.

All three 8,801-state inference packets sealed before labels. Primary [1,41)
retains 23,423 dominant-support rows and 6,902 accepted proposals, all scorable;
all 6 harmful/18 accepted-wrong/worst-point events retained. Episodes already
examined: retrospective diagnosis, not unseen validation. Truth and past50ms
family-correct masks are evaluation-only, never inferred history.

Q1 model-consistency PASS on identical 6,884 accepted correct-family frames:
joint-vector RMS .0582828→.0372067 N m (36.2% lower), p95 .135488→.0714135;
all three starting-phase RMS values improve. Shaft channel supplies much of
the gain; shell channels are not uniformly better in every phase. Q2 current
family discrimination FAIL: useful correct preferences 212→243/294, harmful
correct preferences 2→1/6, no ties/unknown/near-ties. At 35.205 s wrong F still
scores below native physical alternative under M0, M1 and M2; raw M1 rejects
F only because both residuals are high. No unique physical cause established.

Fixed unchanged .03+.10 R norm(filtered F) shadow gates: A has 124 errors,
6 harmful changes and 294 useful corrections. M0: 153/5/264; M1: 132/3/283
(maximum point discrepancy 26.908 mm); M2: 128/6/290; M3: 128/6/290.
M2 point maximum remains 29.843 mm. A post-result row-set check confirms all
30 old useful rejections are restored, with four different new rejections:
+0.3 rad at 14.415 s; +0.9 rad at 17.530, 17.770 and 24.955 s. This is a net
26 fewer false rejections, while losing the one old harmful rejection.
All four shadows fail unchanged I-62 gates; no posthoc M1 promotion,
no current-controller changes or physical trajectory gain claimed.

Nineteen feature and fourteen separate analysis contracts pass inclusive of
development stages. Gap reconstruction control corrected before historical
arithmetic; previous source retained. Producer NumPy 1.26.4 reproduces 228
feature and 594 analysis arrays exactly. Independent 77407 recurrence/history
implementation matches masks/counts/preferences/Q1/Q2/shadow metrics; score
differences <=8.89e-16. System 1.21.5 strict byte comparison fails 84 feature
float arrays; preserved local full-pointwise audit measures <=1.11e-16 N m
and <=1.26e-12 auxiliary norm-share difference. Scientific source unchanged.

Separate sealed verification v2 preserves the strict failure, reconstructs
fresh arrays, checks 36 exact per-frame decision arrays plus structures,
integer/bool/nonfinite patterns and scientific summaries within preregistered
units. Archive-isolated system replay passes while reporting nonexact float
bytes and no portable pointwise floating bounds; hashes cannot prove closeness
when different. No reported value is replaced. Compact archive keeps 9.97 MB
cached primitives, bindings, sources, reports and 11 event windows; large
derived tables and independent duplicate arrays remain local with hashes.

Decision: retain matching filter history for model-consistency diagnosis;
do not introduce its load veto into the velocity estimator. Remaining current
contact ambiguity, candidate geometry and within-interval load distribution
need separate investigation. Preserve the partial success for presentation.
[Record, plots and reproduction](docs/iterations/2026-11-27/contact-load-history/README.md).

## I-65 / 2026-11-27 / implemented, run, analyzed; rejected for integration

Question: does a shared empirical bias/covariance score of the full three-joint
residual distinguish frozen contact alternatives better than maximum absolute
error? This is a different calculation from prior scalar-threshold tuning.
Keep the native LQR, momentum observer, feedforward and 120ms preparation live.

Reuse the I-58 Gazebo/DART Mars figure-eight starts -1/+0.3/+0.9rad, yaw45deg,
44s,5ms, caps [1.5,.6,.6Nm,.3,.3m/s]. No new physics or controller change.
Seal13 source/input files before calibration. Same23423 primary states,
6902 accepted proposals, fixed point domain. Fit on two whole episodes, evaluate
the third; all runs previously inspected, so retrospective internal comparison.
Simulator family labels choose training rows only, not held-out scoring inputs.

One physical correct-family branch/time, F-first then native-family Nalt, with
half total weight per training episode. Same normalized residual scale
.03+.10R||filteredF|| for both candidates. Shared pooled mean/population covariance,
fixed .2 isotropic shrinkage + .05^2 identity floor; squared Cholesky distance.
Raw preceding-interval model M1 primary; separate matched-history M2 control,
never promoted post-result. Pattern distance<=.01 and relative score ties1e-9
abstain. Only clearly preferred Nalt vetoes an accepted proposal, falling back
to ORIGINAL native equivalent point, not Nalt physical point. No history feedback.

M1 relative maxabs→covariance: useful correct preferences244→253/294, harmful
1→2/6. Actual method gain relative to this control, but both minimum targets fail.
A124errors/H6/U294 → covariance163errors/H4/U253:41 useful losses to prevent2
harmful changes, net39 more errors. Phase errors14→14,64→101,46→48; +.3 has
no harmful examples (unscorable safety), accounts37/41 useful losses. All6902
are scorable;6602 are ambiguous same-family alternatives, while all300 useful/
harmful opportunities are known/distinguishable. No denominator exclusions.

Point RMS2.75693→2.76395mm, maximum29.84286mm unchanged above native26.90764mm.
M2 covariance also fails,171errors/H4/U245. All unchanged shadow gates checked;
M1 fails harmful/useful/pooled/+.3rate/RMS/max gates. Good7.875s kept, wrongF
at35.205s still preferred (132.65 vsNalt137.81; both above trainingp95=9.56).
No unique physical cause or improved physical tracking established.

Fourteen method and ten separate evaluator contracts pass, not fullrepo suite.
Initial test launch exited127 before Python because relative venv path crossed
one extra parent; preserved and corrected without science changes. Producer
NumPy1.26.4 replay reproduces129 arrays byte-exact; NumPy1.21.5 differs in float
bytes but keeps discrete decisions and bounded results, no value replacement.
Independent verification and publication evidence are archived with this record;
its initial review schema mismatch and corrected stage are preserved separately.

Decision: reject integration; retain velocity evidence and unchanged live baseline.
Next proposed investigation is frozen physical candidate geometry versus endpoint/
interval single-point load-sharing adequacy at these saved events, not another
cutoff search. Covariance cannot recover a missing hypothesis or unmodeled load
sharing; this experiment does not decide which assumption is responsible.
[Report, comparison, events, sources and clone replay](docs/iterations/2026-11-27/contact-covariance-ranking/README.md).

## I-66 / 2026-11-27 / implemented, run, analyzed; diagnostic only

Question: do I-65 load-ranking failures arise from candidate geometry, or does
assigning the interval force to one current family remain inadequate? Reuse
I-58 native Gazebo/DART Mars figure-eight logs: shaft -1/+0.3/+0.9 rad, yaw45°,
44s,5ms, caps [1.5,.6,.6 N m,.3,.3 m/s]. No new physics, controller, observer,
feedforward, preparation, score, threshold or calibration change.

Source/schema audit establishes last-reported1ms normal-load-weighted contact
centroids versus preceding5ms observer load. The intervening per-contact force
history and true generalized loads are absent. The sampled centroid is not an
exact interval oracle, and CPU latency is not measured. Counts above .05N do
not establish strict single contact. Older substep archives describe other runs.

Feature sources/338inputs (306 original model/asset paths) sealed before private
kinematics;24 analysis source/cache/dependency files sealed before residuals.
All26403 poses valid, no dynamics/collision/contact query. Maps match I-64 within
3.47e-17; I-61 centre/angular/load maps exact. Retain raw finite centroid with
separate material flags. Four fixed diagnostic routes: correct physical F-first/
Nalt C; sampled centroid T; full inferred single-family wrench W; normal-share
common-direction force proxy S. Same pose/raw force/target; no true-force fitting.

All41 lost useful frames known. C→T vector RMS .139264→.105682 N m (24.1%lower),
p95 .318014→.258432;37 improve/four worsen. Registered geometric criterion fails
because the sole -1rad focus frame at32.110s worsens .112722→.164060. Both C/T
have39/41 compatible under the old component bound (one pass gained, one lost).
W RMS .068932,41/41 compatible; S=T there. Controls are not deployed estimators.

Frozen I-65 counterfactual on294 useful +six harmful distinct-family cases only:
useful253→276/294 (27 newly correct, four newly wrong); correct harmful rejection
2→4/6. No ties/unknowns;27/41 lost preferences restored. At35.205s the correct
belt candidate is26.04mm from its sampled centroid; replacement cuts error norm
.42181→.20759 N m and score137.81→43.08 below wrong F132.65. At32.110s a2.79mm
point replacement worsens fit, while W error is .01621 N m. Remaining harmful
misranks31.095/31.175 have active-joint/free-couple discrepancies; lower W error
is not evidence that a wrench classifier would fix them. No tracking gain claimed.

A separately registered post-result ancestry audit bounds single-family C/T/W
error by raw observer loads on structurally inactive joints. Floor RMS is
.03904 N m (13.6%of T squared error) on41focus, .13518 N m (72.7%) on six harmful,
and .00213 N m on stable correct pairs. These are coordinate-energy bounds,
not causal shares. At35.205s shellB floor .20663 remains below the old .25106
allowance; geometry already fixes its rank. Do not attribute all remaining errors
to this floor or proven lag. All300 useful/harmful endpoints have one positive
sampled family load; S=T does not exclude multiple points or interval transfers.

Fifteen geometry/extraction and seventeen separate analysis tests pass, not the
full controller suite. A pre-data statistic-label correction and repeated17-test
stage are retained without inflating counts. Independent hinge loads agree within
4.44e-16 N m; eigen scores within1.82e-12; masks/cohorts/counterfactual codes exact.
Independent structural bounds match exactly. Producer NumPy1.26.4 reproduces177
arrays byte-for-byte. NumPy1.21.5 differs in floating bytes but preserves decisions
and bounded summaries; canonical values retained. Figure layout iterations are
preserved; final one-page overview and eight-page appendix contain14fixed anchors.

Decision: geometry matters but is an incomplete explanation; keep live baseline.
Next proposed: bank coverage versus selected-point quality at these events before
changing search, then matched substep logging to separate temporal transfer from
model/actuation error if needed. Neither follow-up runs here. Preserve progress
for presentation, including the failed primary criterion and remaining ambiguity.
[Report, plots, events and clone replay](docs/iterations/2026-11-27/contact-geometry-load-audit/README.md).

## I-67 / 2026-11-27 / implemented, run, analyzed; conditional bank capacity met

Question: are useful point alternatives missing from the original bank, or does
its fused objective select a different point? Preserve all102 slots, validity,
weights, I-65 calibration and comparison gates. Same I-58 native Gazebo/DART
Mars figure-eight logs: -1/+0.3/+0.9rad, yaw45deg,44s,5ms, existing caps. No new
physics, candidate, online selector, controller, observer or feedforward change.

Use705 fixed ROI states: all294 useful/six harmful opportunities (including all41
I-65 lost useful frames), plus14 I-66 event windows ±100ms. Freeze18 feature
source/inputs before coordinate reconstruction;10 source/cache inputs before
capacity arithmetic. Generator reads a blind allowlist, not truth/covariance.
Original F/Nalt coordinates byte-exact over all26403 states; ROI batch points
within2.22e-16m, exact finite patterns/masks,1e-12m declared tolerance.

Compare original selected, nearest usable, nearest pre-admission and minimum
frozen I-65 load-score points within truth family (evaluation only). Keep wrong
branch fixed; apply original ambiguity/tie rules to every candidate before ANY
reduction. Existing selected membership guarantees baseline nonregression by
inclusion; that invariant is not a new estimator improvement.

Primary target MET: all29 newly correct I-66 reference-point decisions have a
usable original-bank alternative (27 focus useful +two harmful), none unsupported.
Focus conditional capacity27/41 equals sampled reference27; nearest-geometry25.
All-useful ANY capacity280/294 versus253 original/276 reference; harmful5/6
versus2 original/4 reference. These oracle-assisted counts do not actuate or
supply a new achieved error rate. Fourteen focus cases fail both reference and
all usable correct-family options; one harmful case remains unresolved.

Focus median distance selected6.257mm→nearest usable0.813mm (p95 10.579→3.401).
Nearest pre-admission equals usable on every focus/harmful row, so nearest
projection is not lost to admission there. This does not show all excluded
points lack better load score or that bank expansion can never matter.
Minimum-load point distance median3.813mm on focus and19.495mm on harmful,
maximum33.532mm: low residual is not proof of accurate contact localization.

Original per-family fused argmins and all300 original full I-65 codes reproduce.
A separately registered component summary finds nearer-point extra fused cost
normal-prior dominated in26/41 focus rows, velocity in15/41 and allsix harmful;
wrench never the largest positive term. Every nearer point costs more under
the unchanged objective. At35.205s, closer4.696mm versus selected26.036mm has
cost changes (-.1375,-.00407,+5.5402), so velocity outweighs the other terms.
At13.470s normal prior outweighs a tiny velocity benefit. No bug, physical slip
cause or universal replacement weight is established.

Fourteen inclusive helper and twelve separate analysis contracts pass (26
focused tests, not full controller suite). Preserve the initial13-test helper
and pre-data offset/admission clarification without adding repeated counts.
Independent scalar minima/hinge/eigen review confirms all indices, masks,
cohort matrices and29/29 targets; max score difference1.82e-12. Its first review
mismatched nine geometry-only rows because of an out-of-scope load-minimum mask;
corrected review and original failed stage retained, no primary source change.
Producer NumPy1.26.4 replays177 arrays byte-exact; NumPy1.21.5 retains exact
indices/decisions and bounded values with nonexact float bytes. Final one-page
comparison and eight-page atlas retain14 anchors; initial layout retained.

Also authored docs/CHATGPT_CONTROL_CONTEXT.md, a standalone study/context upload
covering mechanism, dynamics, actual LQR/observer/feedforward/preview, inputs,
clipping, timing, live-vs-offline boundaries, I-60–I-67 and presentation FAQ.
It supplies equations and results without requiring the repository; links identify
optional evidence. Independent boundary review and local-link checks completed.

Decision: next target is within-family point selection and velocity/normal-model
assumptions, evaluated on the full cohorts before any integration. No automatic
bank expansion, pure load argmin, new weights or new physics. Interval force
routing remains limited by absent substep truth. Keep live baseline unchanged.
[Report, point clouds, fixed events and clone replay](docs/iterations/2026-11-27/contact-bank-audit/README.md).

## I-68 — 2026-11-27 — matched interval replay exposes hidden force routing

Status: completed instrumented diagnostic, not adopted control improvement.
Reproduce unchanged I-58 native m100_B on Gazebo8.10/DART6.19.5 Mars figure-eight,
shaft−1rad,yaw45°,44s,5ms control/1ms physics, original limits and gains.
Only physical run(5) becomes five run(1) calls; all solver contact data remains
evaluation-only. Freeze74sources/8inputs/two plugin binaries before physics.
Capture44,000solves/8,800holds; all59precisionfields, identical fieldsets and
8,801rows match old native history byte-exact. No new trajectory gain claimed.

Predeclare primary[1,41), broad[32,36), and fixed±100ms windows around7.875,
32.110,35.055,35.205. Integrate every reported point force at its pre-solve
Jacobian in native coordinates, then apply exact observer midpoint angular
rotation. Repeat post-pose sensitivity. Raw observer joint-vector RMS versus
integrated reference is.0000866Nm versus.116254Nm for final-solve-only;
broad.0001227 versus.100878. Both pose controls improve every fixed group.
These are consistency comparisons, not a calibrated sensor error bound.

32.110: three shellB positive-pressure samples then two beltB; raw shellB
load+.016193Nm agrees integrated+.016228, lastsolve0. This establishes interval
transfer here, not CPU latency. 35.205: pressure appears beltB-only, yet two
ADMITTED shellB rows carry26.53/12.72N tangent force with zero normalprojection.
They contribute−.206606Nm versus observer−.206627. Positive depths keep them
in native full-wrench sums, while positive-pressure family labels/centroids/
counts give zero weight. Earlier belt-only inference was pressure-only;
correction preserved. Do not read historical dominant-normal labels as all-force
routing or assert a physically valid zero-normal friction law / proven solverbug.

Separately sealed POSTHOC numerical screen detects1,119near-zero-normal force-
bearing rows in290/8,000primaryintervals; rejectedforcezero, maxFt38.04N.
Pattern also occurs in goodcontrol, so presencealone doesnotcausebadtracking.
Postsolve pressure-weighted slipRMS at35.205 remains.1392m/s versus.000281at
32.110 and.000329at7.875. Intrinsic-normal mismatch7.24°atlater event; these
support model-assumption investigation but do not establish replacementweights.

Fourteen recorder and13separate numerical contracts pass. Preserve initial
roundoff-exact testfailure, wrapper syntax error and lazyNPZ interrupted launch;
corrected5e-16offline tolerance and sealed eager adapter leave arithmetic and
native parity unchanged. Independent40-check traceaudit passes; actualmodel
Jacobian/force map within8.88e-16 and slip1.53e-16m/s overfourfixedintervals.
Three storage contracts; lossless14.13MB package restores36tracearrays and
both10fieldprecisionbindings byteexact onNumPy1.26.4/1.21.5. Cached producer
replay reproduces58scientificarrays byteexact and report values exactly.
Retain layoutstages and narrow earlier pressure interpretation transparently.
Preserve publication reseal failure/correction separately; final19.44MBarchive
omits redundantnativecommandJSON while14.13MBlosslessinputs remaincomplete.

Decision: retain nativeLQR/momentumobserver/feedforward/preparation. Audit the
installed contact/friction force-normal boundary and reference-label semantics
before another selector/weight/particlefilter. Onephase only; exactsolvercause,
otherstarts and improvedtracking remain unproved. Fullrawrolloutlocal; compact
package,5-pageplots/reports, source/protocol/review/failedstages tracked.
[Report, comparison, fixed events and clone replay](docs/iterations/2026-11-27/contact-interval-replay/README.md).

## I-69 — 2026-11-27 — installed solver explains the zero-normal forces

Status: source/controlled/native diagnostic completed; no controller or solver
adoption. Follow I-68's admitted zero-normal tangent-force records. Register
question/SPD3x3 witness before compile/run, then separately freeze74capture
sources/6inputs/5binaries before original native I58 m100_B reproduction.
Preserve LQR/observer/geometry/feedforward/preparation/gains/bounds/plugins.

Official DART6.19.5 source documents tangent boxes fixed once using intermediate
normal impulses; later pivots can change normals without resetting boxes.
Installed header/cached/tag match, installed/cached executable.text exact;
whole-library prefix relocation documented rather than claiming fullhashmatch.
Standalone installed-library SPD witness returns Dantzig success withx=(0,.7,0)
for both earlyflags: frozenboxvalid, finalnormal-dependent boundviolated. PGS
default fails convergence; no solver switching/tuning justified.

Private LD_PRELOAD observation delegates sameinstalled solver/applyImpulse calls,
logging fourfixed5ms intervals in a full44s Gazebo/DART Mars figure-eight,
shaft−1rad/yaw45°,5mscontrol/1msphysics. All59precisionarrays andALL36I68substep
arrays reproduce byte-exact. Newcapture160packets=20Dantzig(successall,PGS0)
+140appliedcontacts. Everyappliedlambda equals original-order parentx exactly;
normal/basis/lambda/dt reconstructforce within3.55e-15N. All140matchold/newexports,
25nonzeroforces unique collisionfamilytags, no signreversal needed.

35.205anchor shellB atactual35.203/35.205s: normalrow1 zero,tangentrows2/3
reference1,applied lambda=(0,.0201248655,-.0172934405)/(0,.0104874728,-.0072003873)
Ns. Both finalcomponent limitszero, originalcallsuccess; recreate26.5344/12.7213N
forces. This localizes those records to applied Dantzig approximation before
export/observer. Acrossselectedanchors12/140contacts violatefinaldependentboxes,
includingtwo goodcontrol rimAcontacts;32.110hasnone (temporaltransferinstead).
No claimapproximationexplainsentiredeviation orbadtrackingalone.

Four core andseven separate adapter contracts pass. Preserve initialsynthetic
exactfloat failure/test-only2e-13correction, prelaunchfallbackbuffer/frictionless-
basis corrections, independent+infinity serializerfailureandcorrection, layout
stage01 overlap/stage02fix. Independentdecoder agrees140contacts/12violationIDs,
59/36parity andall25nonzero same-sign exports. No runtime plugin/library edits.
Two storagecontracts;28,319bytesofpacket/contextNPZ plusmetadata preserveactive
mathematicalvalues, omituninitializedpadding andunknownfulltraceareas explicitly.
NumPy1.26.4replaysall220arrays/reportexact;1.21.5strictfailurepreserved, onlyderived
roundoff≤1.39e-17arrays/3.55e-15report, allinputs/discreteoutputs exact; separately
scopedboundedverificationpasses withoutreplacingvalues.

Decision: keepnativecontroller/observer asbaseline; validatecorrectedapplied
contactsolution(finalbounds+complementarity/convergence) on savedproblems before
controlledshell/belttransfer andtrajectory comparisons. Do not merelyclipreported
forces, whichwouldbreakmotion/wrenchconsistency. No correctedsolverimplemented.
[Report, explanation PDF and cached replay](docs/iterations/2026-11-27/contact-force-boundary/README.md).

## I-70 — 2026-11-27 — temporal hybrid contact estimator; not adopted

**Implemented, replayed and analyzed; six of sixteen adoption gates fail.**
Test the approved temporal-mode proposal on the three existing I-58 native
Mars figure-eight recordings, starting phases−1.0/+0.3/+0.9rad, yaw45°,
44s/control5ms. No new physics, solver investigation, controller change or
physical tracking gain. Baseline source cdb85d5; new estimator modules opt-in.

Implement21modes:4singleton+6two-family sets, each rolling/slip, plusunknown.
Use measured-state/known-geometry features and raw observer9 overprevious5ms;
constrained physical point/force fits and causal HMM with directed interval-load
transition evidence. Nominalfriction.7, pairshare≥.1, forceσ.5N,
moment/jointσ.03Nm, rolling/slipσ.02/.15m/s, normalσ10°, known/unknown
dwell50/20ms, correlation20ms, unknowncost9; fixed priors/affinities inprotocol.
Profile potentials/shortlist covariance are approximate, not calibrated full
contact uncertainty. No future samples, desired motion or simulator contacts
enter inference. Truth-free inputs and all3outputs seal before truth evaluation.

All26,403frames processed; primary23,423dominant-pressure rows reproduce
N/F/A errors412/109/124. New frame evidence305errors; no-edgehistory646;
primarytransition-awarehistory564=140wrong-singletons+223unknown+201pairs.
PerphaseA→primary errors14→85,64→295,46→184. Six failedgates: pooled,
all3phase comparisons, confidentwrong150>124, matchedpoint maximum.
At≥.8 nonunknown confidence, coverage96.74%; confidence is not proof of accuracy.

Mixed gains: all-loadedset errors595→582/23,894, setBrier.049803→.037896.
All471nondominant loadedrows aretwo-family pressure sets; primarylabels453
correctly. Exactlymatched22,999finite-singleton rows: pointRMS2.54550→2.22954mm,
max26.90764→29.45375mm, coverage98.19%; wrong-family points included.
All71stablepressure transitions acquired; absolute latencymedian5ms/p9540ms
versusA p9520ms. Falsechanges97 versusnewframe158, butA30; mostreduction
isunknown transitions, while singleton toggles18→27. Unknown/pair outputs count
as errors ondominant truth and are never treated aszero point error.

Separately sealed posthoc paired analysis: primary fixes26 and loses466
dominant decisions versusA; retains207/294original usefulcorrections and
repairs0/6harmful overrides. Phase+.3supplies197/201falsepairs andall97
confident falsepairs. Longest constantfalsepair is45mssampled disagreement,
15.725–15.765s, with frame evidence already correct atbothends. Edges improve
no-edgehistory by86gains/4losses (net82), but lose5correct pairrows. Highest
nonunknown errorconfidence.994 reinforces alreadywrong frame evidence. These
are descriptive associations, not a unique causal explanation of physical contact.

Verification:69contracts in7disjointselectedfiles pass (not fullsuite; earlier
inclusive stages notadded). Independent probability-domain recurrence matches
all3support/transition decisions;14/14Cartesianforce fits agree at6fixedframes,
maxobjectivegap3.57e−13. Isolated uncached replay matches108prediction/evidence
and18feature arrays exactly from10.52MBportable primitives. Preserve plugin
setupfailure, unfinishedprelaunchguard, scalar-packagingcorrection andlayout1.
Pressure labels arefinal1ms normal load, observer spans5ms; existingI68/I69
qualification remains. No real-time5ms deployment or closed-loop gain validated.

**Decision:** retain opt-in prototype/evidence; keep live gain-scheduledLQR,
momentum observer, support locator, feedforward and incoming preparation.
No outcome-driven parameter sweep. If revisited, test likelihood calibration
and single-versus-pair evidence independently before integration; this is a
proposal, not a demonstrated remedy. Solver work remains parked per user.
[Full record, four-page PDF, plots and portable reproduction](docs/iterations/2026-11-27/temporal-contact-modes/README.md).

## I-71 — 2026-11-27 — remove endpoint pair states; stop this HMM version

**Completed diagnostic; four of eight continuation checks fail.** Approved one
bounded saved-log test after I-70: retain singleton/unknown current endpoints
and existing two-family interval-transfer likelihoods; compare frame, no-edge
history and primary edge-history. Same three I-58 native Gazebo/DART Mars
figure-eight recordings, shaft−1.0/+.3/+.9rad, yaw45°,44s,control5ms; baseline
dd4f74b. Live LQR/observer/support/feedforward/120ms preparation and assumed
1.5/.6/.6Nm,.3/.3mps bounds unchanged. No new physics, NNLS/geometry fitting,
solver work, parameter sweep or driving/tracking claim.

Preserve original diagonal holding probabilities (known/unknown dwell50/20ms)
and relative allowed jump odds while removing pair destinations; initial prior
conditioned onto modes0..7,20. Other modes have exactzero probability. Original
costs, validity and selected complete-fit candidate IDs copied byte-exact; new
physical pointlookups use only original currentendpoint IDs. Noise, geometry,
shortlist, friction, velocity/slip costs, priorratios, affinities, correlation20ms
and all other I-70 parameters remain fixed. Removing destinations necessarily
changes jump probabilities; whole-row renormalization was not used.

Protocol SHA65ee9a3a… registered before new extraction/filter arithmetic. All3
outputs seal (74c29308…) before truth evaluation. All26,403frames processed;
same23,423dominant and23,894loaded rows, nativeN/rawF/guardedA errors412/109/124
reproduce. Restricted frame303errors=62wrong-single+241unknown; no-edge492=
166+326; primary425=155+270. OldI70 frame/noedge/primary305/646/564. Restriction
helps oldprimary by139, but newprimary is122worse than matchingframe and301
worse thanA. Phaseframe→primary:56→83,110→160,137→182. Transfer edges help
no-edgehistory by67errors; they do not rescue the result.

All471true two-family pressure rows remain in the denominator and necessarily
fail the restricted current-state bank. Loadedset errors896=425+471 versusA595
andI70primary582; setBrier.063652 versusA.049803. CurrentHMM/A exactlymatched
23,153finite-singleton rows: RMS2.61048→2.32530mm, maximum26.90764→29.45375mm,
coverage98.8473%, A-missing0. This is a different matched subset fromI70; no
direct across-subset RMS gain claimed. Wrong-family point errors retained.

All71defined pressure transitions acquired,0misses,10reverted/85false versus
frame17/156, absolute latency median0ms/p9540ms. Confidentnonunknown coverage
97.78% with76errors; unknowns remain errors and provide no confidentcoverage.
Continuation fails pooled+all3phase error tests; all4timing checks pass.
Original16adoption gates unchanged:7fail (pooled+3phases,loadedset,Brier,maxpoint).

Verification:27newcontracts across3disjointfiles (4input,14inference,9evaluation)
pass; earliercomponent reruns overlap and are notadded. Original21metric
contracts are reused history. Four separate independent-verifier contracts pass
(31newfocused total; initial3overlapcorrected4, notadded). Independent9-state
probability-domain recurrence
matches decisions/points/IDs/prefix101 onall3, maxprobabilitydifference6.66e−16.
Preserve verifierstage01 boolean-subtraction formatter failure; stage02 fixes
comparison plumbing only, with addedcontract and no recurrence/parameter change.
Fresh Python-I portable replay reproduces all81prediction arrays byte-exact from
2.83MBpackets. All checks are selected subsets, not a fullrepo test run.

**Decision: STOP_THIS_HMM_VERSION**, honoring the predeclared stop rather than
tuning after the result. Keep selected live baseline and rejected evidence.
The score itself is already weak without history; currentpair-state restriction
does not rescue it. This does not prove a unique physical cause or reject all
temporal/particle methods. Sampled last1ms positive-pressure labels differ from
the previous5ms observer interval/all force routing; existingqualification stays,
solver work remains parked. No new estimator is promoted or extra branch begun.
[Full record, three-page PDF, fixed event and portable reproduction](docs/iterations/2026-11-27/endpoint-pair-ablation/README.md).

## I-72 — 2026-11-27 — geometry-first velocity selector; mixed, not adopted

**Implemented/tested; four of ten gate rows fail.** Choose one original
rank-active physicalpoint per family nearest observer equivalentpointN, with
exact squared3D-distance/IDties, before unchanged I-60 fused/velocity ranking.
PrimaryC uses accepted fused physicalpoint/family elseexactnativeNfamily/point.
Nativeidentity/loads remain separate forfallback, neverranking. Newoptin
geometry_first_contact.py andtests; no liveimport/default changes, newgeometry,
NNLS, HMM, forcescore, threshold sweep or physics. I-71HMM remainsstopped.
Base0bfca57; same3I58nativeGazebo/DARTMarsfigure8,shaft−1/+.3/+.9,yaw45°,
44s,5ms,26403frames; selectedLQR/observer/support/rolling-holdingFF/120msprep,
caps1.5/.6/.6Nm,.3/.3mps unchanged. Allthree episodes previouslyinspected.

Protocol0ed9c46b… before newselection; source/inputseal73debf3d…; all3outputs
955f3bd7… seal before new-outputtruth scoring. Original9projectedarrays/case,
directNanchor exact; originalVALIDcoordinates copied byte-exact fromfrozenI70
bank, notclaimingunstoredI60fullgeometryidentity. SparseinvalidcoordsNaN,102IDs
andmasks retained. Fullpackets41.01MB. Missingactivepoint errors; missinganchor
abstains+nativefallback. AlloldI60eligibility/scales/confidence rules fixed.

Same23423dominant/23894loaded rows: N/oldF/A errors412/109/124 reproduce.
NewrawF118,VG117, primaryC127, secondaryVG/native126 (no winner switch).
A→Cphaseerrors14→14,64→67,46→46. Acceptance6902→6848 (54fewer): oldfixed
ambiguous-motion7970 coverage86.5997→85.9222%, fullprimary29.4668→29.2362%.
Bothcoverage failures shareanumerator, notindependent evidence. Cgains6/loses9
againstA, retains286/294usefulcorrections, repairs1/6harmful and1/18acceptedwrong.
Newaccepted16/6848wrong versusN301onexactrows; accepted-onlyprecision notCgate.

All23423pointrows finite,wrongfamilies+fallbackretained; targetrawdominant-family
pressurecentroid, notI60equiv-raw. N/A/C RMS3.13609/2.75906/2.90997mm,
p957.38848/5.79700/6.34283mm, max26.90764/29.84286/25.56590mm. Allpointguards
againstN pass. CbettersAmax butworsensAmean/RMS/p95: no all-objective win.
At35.205 CstillwronglyshellB vspressurebeltB, point29.84→25.57mm; native15.16mm.
At7.875 bothA/CcorrectshellA, point6.47→8.00mm. Atp09012.555 newabstention
repairsoldharmfuloverride20.56→.55mm. Fivefixedanchors/all6harmful retained.

All471pair-pressure rows remain errors forsinglesC; loadedset598versusA595.
Timing71matched/0miss,p9520ms,22reverted/30false versusA20/30, diagnosticonly.
Failedgates: pooledC<=A,+.3phaseC<=A,bothredundantcoverage constraints. Other
phase/pointcoverage/RMS/p95/max guards pass. Globalpoint guards do not imply
everyindividualpoint improves. No post-result threshold/weight adjustment.

Verification:39newcontractfunctions (16core+6consumer+4input+13evaluation),
5includedsubtests notadded; earlier12eval overlaps13final, preliminaryinput4
overlapsfinal4. Fourseparateindependentfunctions (43newfocusedtotal) matchall79
fields/case; choices/IDs/masks/flags/families/physicalpoints/fallback exact,
maxnumericdifference2.22e−16. Preserve firstreference unavailable-distance
infinity-vs-NaN sentinel mismatch; correctedreference changes diagnostic only,
no selector/gate change. Prefix/batch/inputimmutability checks pass. FreshPython-I
NumPyreplay237arrays exact,17decodedinputarrays/caseunchanged. Notfullreposuite.

**Decision:** configuredselector notadopted; retainoptinimplementation/spatial
tradeoff andoriginallivebaseline. No secondarywinnerpromotion/controller or
trajectorygain. Nearestestimatedanchor isnotnearesttruth; actualslip canfavor
anunloaded body'svelocity. Sampledlast1mspressure versusfilteredpreceding5ms
observer/allforceroutingqualification remains; parkedsolver/camera/hardware work
notresumed. [Full record, PDF, physical candidate plots and reproduction](docs/iterations/2026-11-27/geometry-first-contact/README.md).

## I-73 / 2026-11-27 / analyzed, not adopted: fresh S-path rolling-reference comparison

**Final outcome:** All nine fresh 45 s Gazebo/DART runs complete without declared
physical failure. Fixed geometry-plus-velocity C improves tracking at −1.0 rad,
regresses at +0.3 and changes little at +0.9. It fails 12/36 control checks;
all 101 setup checks pass. Retain the original selected pipeline and keep A/C
experimental. Proposal, failed site screens and setup chronology follow.

**Question:** Does the fixed I-72 geometry-first candidate improve actual motion
over native observer contacts, despite its mixed offline classification result?
The user approved a new S-shaped or figure-eight test. Use a new gentle S and
final stop, comparing native (N), guarded I-60 velocity (A), and geometry-first
I-72 (C), at shaft phases −1.0, +0.3, +0.9 rad and robot yaw 45°.

**Proposed change:** Override only rolling joint/belt reference velocities and
rolling feedforward when the fixed candidate is accepted. Retain the original
LQR, momentum observer, native force/load/normal/gain routing, holding torque,
120 ms preparation and final limits. This changes LQR velocity errors as well
as feedforward; it is not an isolated additive-torque test. The zero-velocity
hold bypasses direct rolling selection, so settling tests arrival/history effects.
No adoption or retroactive acceptance of I-72 is implied.

**Registered site inspection:** Fixed global S origin (−1.79, 7.22) m,
`R113° [1.2u, .14 sin(2πu)]`, quintic progress, 3 s initial hold, 32 s motion,
10 s final hold. Before any new terrain arithmetic, freeze source/DEM/feature
hashes and inspect 1601 times plus a 0.15 m sampled corridor. Screens: within
DEM, maximum facet slope 8°, total corridor relief 0.08 m, and 0.25 m clearance
from projected rock/lava triangles. These select an offline fixture only;
the controller receives no map. Failures and setup corrections will be retained.

**Baseline:** revision `87a17cb`, selected Gazebo/DART native LQR/observer and
flat gain bank, 5 ms feedback / 1 ms physics, caps 1.5/.6/.6 N m and .3/.3 m/s.
No controller or gain tuning. Closed-loop acceptance and source/input seals must
be registered before physics. Implementation, site checks and new experiments
are pending; this entry records a proposal, not a completed result.

Evidence will be archived at
[contact-reference-control](docs/iterations/2026-11-27/contact-reference-control/README.md).
Local protocol: `results/contact_reference_control_20261127/protocol/map_stage01.json`.

**Site stage 01 completed, rejected before physics:** Original proposed S center
reaches 11.18° facet slope; 0.15 m corridor reaches 14.09° and 109.3 mm total
relief. It fails the fixed 8° / 80 mm screens despite passing feature clearance
(nearest projected rock about 0.662 m). Four synthetic route contracts pass.
Retain the rejected site. Register stage 02: same shape, orientation, timing and
screens, finite ordered 5×5 origin grid around the earlier figure-eight region
(−1.6, 9.6) m, offsets −.8/−.4/0/.4/.8 m. Inspect nearest offset first, deterministic
ties by dx then dy, stop at first passing site. This is map-only selection;
no controller outcome exists and no threshold is relaxed.

**Site stage 02 completed, rejected before physics:** None of the 25 registered
origins passes the unchanged 8° corridor facet-slope screen. The smallest
maximum is 11.288° at (−2.4, 10.0) m, with 75.69 mm relief. DEM bounds and
projected feature clearance pass at every site. Stage 03 registers the same
ordered 5×5 offsets around the source-documented gentle-circle region
(12.41, −1.85) m, retaining all geometry, timing, screens and first-pass policy.

**Site stage 03 completed, rejected before physics:** All 25 further sites also
fail the 8° facet screen (minimum maximum 13.709°, with other screen failures at
that site). The source's broader descriptions of gentle ground do not establish
small slopes on every unsmoothed 9.4 cm DEM triangle. No physics has run.
Stage 04 explicitly revises the offline maximum-facet screen from 8° to 12°,
selecting the already inspected stage-02 least-steep site (−2.4, 10.0) m,
11.288° corridor maximum and 75.69 mm relief. Keep the 80 mm relief/0.25 m
feature-clearance screens and all shape/timing/controller settings. This is a
documented fixture-screen revision before any controller outcome, not a passed
original screen or a controller improvement. No further site search is planned;
describe this fixture as moderate faceted Mars ground, not flat/gentle ≤8°.

**Implemented / launched:** Selected-site final map check passes revised
screens: 11.28809° maximum corridor facet slope, 75.69265 mm relief, projected
rock/lava clearance ≥1 m. Route contracts: four unique functions pass at both
origins (repeated execution is not eight tests). Adapter/runner: 18 disjoint
focused functions pass (13 adapter, 4 runner, 1 native-identity with two included
subtests). Native wrapped/original moving and stationary commands, diagnostics
and controller/observer history are byte-exact. Limited implementation parity
at 39 fixed old states reproduces A/C masks, IDs and accepted labels; numeric
features/points/scores meet 1e−12 absolute+relative tolerance. This is not a new
accuracy test or the full repository suite.

Before physics, protocol `30f37fabc23b76dab3caf9eca50fa9221c2cfefcae29385978303c57e550fbdf`
binds 86 control/runtime/runner source files, 14 input/report/gate files, both
plugin binaries and the original gain-cache bytes. Acceptance definitions are
fixed before runs. Pure evaluation code is separately sealed and tested before
new outcome analysis; it cannot affect control. Nine new cases launched with
three isolated processes at a time. All outputs must be sealed before campaign
evaluation. At launch, execution/acceptance were pending and no gain was claimed.

**Completed experiment / evidence:** Nine cases, 81,009 physical-state frames,
same-phase initial state/prior commands and fixed world XY/V/A clocks exact;
all complete 45 s, no declared failure, finite state/held commands, applied caps
and actual prior-input history pass. All 86 sources, 14 inputs, both binaries,
original gain bytes and 72 output artifacts verify. All-nine output seal:
`54da1644bfd407e955e7f08a064315eb24e4a2405c51d139c25045ad885474ba`.
Canonical evaluation runs once, after all outputs and evaluation sources seal;
all 101 setup contracts pass. Twenty-two final evaluation contract functions
pass, inclusive of the earlier 21, not additive or the full repository suite.

Moving timed XY RMS N/A/C in mm: −1.0 **47.31/44.39/45.38**;
+0.3 **22.85/27.05/27.53**; +0.9 **23.37/23.53/23.47**.
Final XY error N/A/C: **4.86/1.93/1.79**, **7.02/5.57/28.42**,
**41.41/26.31/44.12** mm. C's −1.0 peak error improves 179.59→151.08 mm,
but late world-vertical angular-speed peak grows .1515→.9714 rad/s. +0.3 also
regresses tracking, final position, lean peak and late rotation. +0.9 mostly
matches moving tracking but fails the late rotation nonregression margin.

All three C reference-exposure gates pass: 1.040/1.525/.100 s, measured only
against same-current-state native rolling vref/FF, not a complete prepared/clipped
native command. The last phase has sparse intervention. Twelve of 36 primary
control checks fail: −1.0 three, +0.3 seven, +0.9 two. A remains secondary;
no post-result winner switch or threshold tuning.

**Settling qualification:** None of nine meets the simultaneous final-2 s goal
radius ≤20 mm, XY speed ≤.02 m/s, |world vertical ω| ≤.05 rad/s, raw-reference
up error ≤2° conditions, or a sustained 2 s entry anywhere in the 10 s hold.
All fail rotation. At −1.0, all return within 6 mm over the final 2 s but retain
excess speed/rotation; +0.3 native/A meet the other three criteria and fail only
rotation. Do not call these all position
return failures. Heading is free in the original selected controller. The final
stationary branch bypasses new rolling selection, so this tests arrival/history,
not a new selector-based hold law. Absolute tilt differs from reference-up error.

**Setup corrections retained:** Before outcome analysis, source review finds the
metric-fragment hash is an input binding, not a source binding. Preserve initial
21-contract stage; corrected verifier and actual-schema test pass 22 inclusive.
No physics or gate changes. Three first media-preview invocations fail before
drawing due to float32 native rollouts versus float64 precision arrays. All 36
encoding-cast checks match; corrected media uses exact saved poses. Preserve
failed sources/logs, corrected previews, four inclusive media contracts and all
three full comparison videos (901 frames, 20 fps, 45.05 s encoded, saved time 0–45 s).
Decoded first/middle/final frames for every phase pass manual/machine QA.

**Decision / limitation:** Not adopted; selected LQR, momentum observer, native
support locator, rolling/holding feedforward and 120 ms preparation remain.
This is rolling-reference routing, not full support-force/gain estimation;
it establishes neither the physical cause of every correction nor general
multi-contact performance. I-72's failed offline screen stays failed. One fixed
new S per method/phase is not a statistical replication study. Native −1.0 now
has the largest moving RMS, so its favorable ranking on some earlier figure-eight
cases is not universal; route and site both change and are not isolated here.
Solver/HMM/camera
directions stay parked. Full record, plots, two-page PDF, all videos, original
sources/tests, failed setups and reproduction are at
[I-73 evidence](docs/iterations/2026-11-27/contact-reference-control/README.md).

**Archive / teammate transfer verified:** 501 bound compact files, 28.23 MB
including manifest; the separately identified local raw/media bundle is
155.01 MB, SHA256 `e9931ad3d650cdb94291f834c784e5ea2deb25e376f53bcdeb7fe84bed8cb5ff`.
All 32 members match original bytes. An isolated actual restore verifies all
compact files, 30 raw result/media files and the frozen gain cache, preserving
an unrelated sentinel and installing no live code/plugins. Nine 50 ms plot-only
projections retain exact indexed bytes and terminal states; they are not metric
replay inputs. Six scoped package/restore contracts pass separately. Final
post-packaging QA is beside the immutable evidence tree; source/gate/data and
archive contents verify without another simulation or metric run.

**Follow-up planning review / proposed only:** After the user asks whether to
try another direction, pause further A/C selector changes and return to the
unresolved native goal-hold question from I-58. Proposed next deliverable:
annotated native I-73 command decomposition over the existing 35–45 s holds,
using +0.9 (remaining XY drift/speed) and +0.3 (position/speed/lean pass, rotation
only) as contrasting cases. Separate position, attitude/angular-rate and drive-rate
feedback, derived rolling shaft error, support feedforward, preparation, fade
and clipping. Keep world-vertical rotation distinct from body-axis rates.

Source review confirms exact-zero desired velocity bypasses the A/C rolling
hook, while native contacts still affect balance gains, support torque, normal
and preparation. `heading_gain=0` disables the dedicated heading helper, but
the original LQR still contains angular-rate feedback; do not assume no damping
or prescribe a new damper before inspecting existing contributions. Algebraic
decomposition identifies command sources, not a unique physical cause. A later
matched intervention is needed to test any proposed correction. No new physics,
controller implementation, estimator tuning or completed command audit is claimed
by this planning note; the selected baseline and I-73 decision remain unchanged.

## I-74 / 2026-11-27 / analyzed, experimental not adopted: bounded starting-heading hold

**Final outcome:** All six matched 45 s runs complete and all 95 setup checks
pass. H improves stopping at −1.0/+0.3, but only −1.0 also meets the added
heading tolerance. Twelve of 66 fixed checks fail; original native N remains
selected. Both the gains and regressions are retained below.

**Question / authorization:** The user approves comparing the unchanged native
baseline N with native plus bounded heading hold H on the same three I-73 S-path
starts. Can the existing heading helper reduce rotation without worse tracking,
balance or saturation? This is a separate experiment, not a change to I-73's
failed contact-selector result or the selected defaults.

**Fixed change:** Keep `mode='hardware'` (simulation information boundary),
least-squares rolling, `track_contact_point=False`, original flat LQR/gain cache,
momentum observer, native support locator/load/normal/gain routing, rolling and
holding feedforward, 120 ms preparation and final actuator bounds. H enables
existing `heading_reference='start'`, `heading_actuation='shells'`, heading gain
0.2 N m/rad, damping 0.06 N m s/rad, helper torque cap 0.15 N m and horizontal
reaction budget 0.05 N m. This fixed combination is a new trial, not a claim of
prior validation. Original eligibility, lever cutoff and error clamp remain.
The target is actual initial heading throughout the full episode; it does not
switch at the goal. Current baseline already has LQR angular-rate feedback.

**Comparison:** Six new Gazebo/DART runs, N/H × requested ground-relative start
phase −1.0/+0.3/+0.9 rad, yaw 45°. Exact I-73 S bytes: origin (−2.4, 10.0) m,
3 s initial hold +32 s smooth motion +10 s final hold, 5 ms control /1 ms physics,
caps 1.5/.6/.6 N m and .3/.3 m/s. Reuse the registered moderate faceted Mars site,
assets/plugins and seven ground-verification points; no site search or relaxed
terrain screen. Fresh N common full-precision arrays must reproduce I-73 N;
preserve any replay/setup mismatch. All six outputs seal before analysis.

**Predeclared screen:** Each H phase must reduce wrapped heading-error RMS over
3–45 s and integral of absolute physical world-vertical angular speed over
29–45 s by at least 20% versus matched fresh N. Retain I-73 tracking, attitude,
speed, acceleration and late-motion nonregression margins; add full-world-z
speed, command-step and saturation/clipping guards. Original simultaneous
settling and settling plus ≤10° heading error are descriptive, not the sole
adoption criterion. Require at least .10 s held heading-helper activity per H
phase (torque norm ≥1e−4 N m); this is before fade/clipping, not an applied-command
counterfactual. Evaluate every phase, preserve failures, no post-result tuning.

**Status:** Result-owned runner/telemetry, focused checks and frozen protocol
are being prepared. No new physics, result or demonstrated heading improvement
yet. The previous saved-log command audit remains an unexecuted proposal; this
user-approved heading experiment is the next intervention.

Evidence will be preserved at
[heading-hold-control](docs/iterations/2026-11-27/heading-hold-control/README.md);
large data/media remain under `results/heading_hold_control_20261127/` or its
explicitly named shareable bundle. Sources/gates/inputs freeze before physics;
pure evaluation code seals and passes focused contracts before outcome reads.

**Implemented / launched:** Twelve focused runner/telemetry functions pass
(eight existing-helper telemetry, three parameter/registration guards, one
full native N/H command/info/history identity function with four included
moving/stationary subtests). No production source/default changes. Fixed route,
original terrain assets/plugin/gain bytes and fixture receipts verify. Original
I-73 N precision/metadata and protocol/output seal are copied byte-exact into
the dedicated I-74 input subtree for portable reproduction; no old scoring is
changed. Before physics, protocol
`aa3d290f3278f515ffdc47042ae8725c69166f28cecf819d26f2541eac4e82a8`
binds 80 control/runtime/runner sources and 22 input files, with unchanged
gain/plugin hashes. Read-only N/H preflight passes; six fresh processes launched
three at a time. At launch, experimental completion and acceptance were pending.

**Completed experiment:** Six new Gazebo/DART episodes, 54,006 actual state rows,
no declared physical failure; all 80 sources, 22 inputs, gain/plugins and 48
sealed artifacts verify unchanged. Output seal:
`40e9b4ccbfe7d5bd268828e60a3478c1175180bd38416e7f2270ef94f6054424`.
All 95 setup checks pass. Fresh N matches 46 shared I-73 numerical arrays per
phase byte-exactly (21 required core fields). H helper activity is
43.110/42.120/29.215 s before fade/clipping, not a complete applied-command
counterfactual. No parameter retuning or contact-estimator change.

Moving timed XY RMS N→H in mm: **47.31→24.38**, **22.85→24.00**,
**23.37→33.69**. Final XY errors: **4.863→.155**, **7.018→2.868**,
**41.410→53.460** mm. H−1.0 peak XY error improves179.59→50.05mm. Heading
RMS over 3–45 s is 47.09→46.55°,116.24→34.09°,104.04→82.12°. Physical late
absolute world-z rotation over 29–45 s falls 68.88→65.79°,202.21→65.52°,
356.28→37.71°. Full heading error and physical rotation are distinct metrics.

H−1.0/+0.3 satisfy the original simultaneous final-2 s position/speed/rotation/
lean criteria; first sustained 2 s entries start 35.480/35.455 s. Only H−1.0 also
meets the added≤10° heading criterion. H final heading errors are
**2.67/56.40/91.42°**. H+0.9 is nearly motionless at the wrong position/heading.
All native final settling outcomes reproduce I-73. Settling is descriptive and
cannot substitute for the fixed heading/nonregression gates.

**Screen / regressions:** Twelve of 66 checks fail. −1.0 fails both 20% heading
benefits, peak absolute tilt/late world-z speed and normalized command-excess
RMS (five). +0.3 fails raw-reference lean peak, full/late world-z peaks and
normalized command-step peak (four). +0.9 fails moving/full-peak/final tracking
margins (three). All saturation-frequency margins and actual input caps pass;
frequency alone misses a huge request-magnitude outlier. In−1.0, normalized
clipping excess RMS is 34.8845 versusN.192865, despite clipping fractions only
.733% versus.556%. No actual applied command equals those enormous requests.

**Posthoc fixed-time availability:** At35/45 s in H+0.9 the helper is ineligible:
neither estimated shell satisfies≤5% unloaded share and the shell-axis vertical
lever magnitude.0653 is below.12. Heading command is zero despite −91.4° raw
error. This identifies the existing helper's eligibility dead zone, not an
absolute absence of every possible yaw strategy. At+0.3 45 s the helper remains
eligible and commands about.05074 N m per shell despite −56.4° error; inactivity
is not a universal explanation. No physical intervention in this diagnostic.

**Posthoc command spike / bounded ledger:** At16.670 s in−1.0 H, original
rolling joint-speed references shaft/shellA are −6554.839/−23638.338 rad/s,
versus actual+.322/−6.999. LQR joint-velocity-error blocks create approximately
−1498.263/−1892.688 N m. Total request
`[−1498.545,−1892.619,−61.216,0,0]` clips to
`[−1.5,−.6,−.6,0,0]`. Heading adds only −.070819 N m on shellB; rolling FF,
preparation and fade deltas are zero. The algebraic source is the rolling
joint-speed reference entering LQR, not a giant direct heading torque. One5ms
row in the fixed±25ms context; ordinary refs return 16.675 s. Jacobian conditioning
was not logged, so near-singularity and the whole physical cause remain hypotheses.
All six maxima/contexts and 42 algebraic ledger identities are retained separately;
maximum residual2.274e−13. These are not additional software tests or new gates.

**Verification / media / archive:** Twelve scoped runner/telemetry and 23 final
evaluation functions pass, inclusive of the earlier 21 evaluation execution.
Source review corrects an evaluator alias and distinguishes raw versus clipped
heading error before data/media reads; no physical setup failed. Four media
orientation and six package contracts are reused, one new heading-wrap/target
media function added. All three full N/H videos preserve saved 0–45 s,901 frames
at 20 fps,45.05 s encoded, with decoded first/middle/final frame QA. Full raw data
stays local/in a named lossless bundle; tracked 50 ms projections are plot-only.

The first archive curation captures its own active stdout log, invalidating that
log's input binding after completion. Preserve the first packet/bundle/source/log
hashes locally; corrected second curation avoids self-scanned output. No physics,
scientific output or media changes. Final immutable compact record:404 bound files,
22.69 MB including manifest; raw/media bundle135.73 MB, SHA256
`77ace8b016a40bc75190bebeaf1ece53a656b0dde4e3dfee23408bd8d387ddde`.
All 32 members match. Actual isolated restore verifies404 compact/30 raw files and
gain cache, preserves unrelated sentinel, installs no live code/plugins. Final
QA sits beside the immutable evidence tree.

**Decision:** Keep original N selected and H experimental. Improved stopping is
material progress but not robust all-phase heading control. Preserve the
configuration-dependent availability, remaining heading offsets, transient
regressions and identified rolling-reference/LQR request problem. No default
promotion, solver/HMM/camera/hardware change or post-result parameter sweep.
[Complete I-74 record, plots, PDF, videos and reproduction](docs/iterations/2026-11-27/heading-hold-control/README.md).

**User clarification / proposed objective, not implemented:** The intended
platform heading should face the desired trajectory tangent, rather than keep
its original orientation. I-74 remains a completed fixed-start-heading test;
its result is not relabeled as tangent-heading tracking. A future target would
use `atan2(vy_desired, vx_desired)` while moving, or the geometric path tangent,
with continuous angle handling, bounded target rates and an explicit stop/
reversal policy. At a stop retain the last valid direction. Desired yaw rate
should accompany a moving heading target; the existing helper damps absolute
world-z rate and has no trajectory yaw-rate reference yet.

The S initial geometric tangent is about 149.24°, while the I-74 robot starts
at 45°: about 104° initial misalignment must be handled explicitly, with matched
initial conditions or a declared alignment phase in any future paired test.
Changing this reference does not alter physical holonomy. Current rolling
allocation solves two translational contact rows, not independent planar
`(v_x,v_y,yaw_rate)` tracking. Omnidirectional translation does not establish
full planar independence, and helper failures do not prove a mathematical
nonholonomic classification. Full contact constraints and coupled balance/
actuation authority would need analysis before claiming a holonomic chassis.
Holonomic configuration constraints and the mobile-robot shorthand for a
holonomic/omnidirectional base are distinct concepts; no new constraint needs
to be added simply to request path-facing heading. Verified explanatory sources:
[Modern Robotics §2.4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/2-4-configuration-and-velocity-constraints/)
and [§13.1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-1-wheeled-mobile-robots/).
No new simulation, controller change or demonstrated path-facing result in
this clarification; the original selected baseline remains unchanged.

## I-75 / 2026-11-27 / analyzed, experimental not adopted: trajectory-tangent heading

**Question / authorization:** User approves testing the clarified objective:
face the desired trajectory tangent. I-74 remains a fixed-start-heading result;
this is a new matched experiment, not a relabeling or tuning of that outcome.

**Fixed plan:** Keep original native LQR/gain bytes, momentum observer, inferred
contact/normal/load/gain routing, rolling/holding feedforward, preparation and
final bounds. Compare native N with result-owned tangent-heading T, using the
same .2 heading gain, .06 rate damping, .15 N m helper cap, .05 N m horizontal
reaction budget and existing lever/load eligibility/error clamp. T changes
the heading target and rate-error reference. Its derivative feedback uses exact
Euler heading rate from the projected body-forward-axis derivative; physical
world-z rate remains separately logged. Original N is untouched.

**Reference / initialization:** Exact prior S source and moderate faceted Mars
site, 3 s initial hold +32 s motion +10 s final hold. Analytic geometric tangent
exists at rest; raw=command with no stateful governor if registered .35 rad/s
rate/.5 rad/s² acceleration guards pass. This is a smooth reference-design
assumption, not a claim of actuator feasibility. Hold the last endpoint tangent
at the stop. Both N/T start with yaw argument149.242843° (initial path tangent),
same XY/q/v and requested phase−1.0/+.3/+.9. Actual initial Euler error must be≤1°.
This changes initial yaw from prior45° episodes, so create a fresh paired N
baseline; do not demand numerical replay against those different starts.

**Screen fixed before physics:** Each T phase needs at least20% lower raw-tangent
heading-error RMS and exact Euler heading-rate tracking RMS over3–45 s versus
matched N. Keep original tracking/lean/tilt/speed/50 ms acceleration, clipping
fraction/excess and command-step guards; rate-error peak gets a nonregression
margin. Intentional turning makes absolute rotation travel/peak inappropriate
as primary nonregression targets; report them separately. Four/five-condition
final settling is descriptive. Preserve the I-74 rolling-reference/LQR spike
finding; this experiment does not change its allocation or erase that risk.

**Planning-stage status (retained):** Pure reference, adapter/runner, focused
contracts and frozen protocol are being prepared. No new physics/result yet. Reference-only stage01
is registered before timed-grid checks; no new map search. Every source/setup
correction, regression and decision will be preserved, with raw/full media local
or in a named bundle. The original selected default remains unchanged.
[I-75 record](docs/iterations/2026-11-27/tangent-heading-control/README.md).

**Pre-run scope review:** Keep the declared heading-helper overlay. Native
LQR angular-velocity references remain zero, and rolling allocation remains
translational. Those existing rate terms can oppose intended turns; this tests
the new helper alongside that baseline, not a coordinated planar-pose tracker.
Changing both LQR angular references and rolling Jacobian/rate bookkeeping
would be a separate material intervention, with the tilted world-up reference
handled consistently. Preserve this known limitation before outcomes; exact
K/error and command terms allow later algebraic inspection.

**Reference check completed:** Stage02 snapshots source/inputs before 9,001
reference samples. Raw=command exactly, no active governor; sampled rate peak
.231862 rad/s and acceleration.0692701 rad/s² stay below .35/.5 guards.
Analytic conservative bounds .269872/.232099 also pass. Tangent spans
76.7572–149.242843° and has zero rate/acceleration in both holds. Five unique
reference contracts pass. Stage01 loader fails before arithmetic due protocol
key mismatch; preserve its source/trace before correcting loader only. No
physics, contact inference or terrain sampling in reference validation.

**Implemented / launched:** Twelve scoped adapter/runner functions pass
(eight adapter, three protocol, one real-controller identity with four included
subtests). N output/info/history identity includes tilted/angular-rate states;
T versus original helper equivalence is scoped to level/pure-yaw constant-target,
zero-rate cases. Exact Euler-rate finite-rotation derivative checks pass.
First test launcher resolves the venv symlink to system Python and fails imports;
preserve source/logs. Corrected stage02 uses the venv executable, same control
source bytes, and passes all 12; no physical setup failure or source-law change.

Before physics protocol
`d579e1a21890b2da48dbd5c664ddbb692a1bb5c67f112262fbdf2b95500671ee`
binds 83 control/runtime/runner sources and 17 inputs, with unchanged gain and
Gazebo plugin bytes. Native preflight passes all registered cases/settings;
six fresh isolated processes launch three at a time. Completion and scientific
acceptance are pending at launch; source/gate/defaults remain fixed.

**Completed outcome:** All six Gazebo/DART episodes complete 45 s without a
declared physical failure; all 212 setup checks pass. Canonical evaluation runs
once after source/input sealing. T fails 15 of 60 fixed control checks:
**FAIL_TANGENT_SCREEN**. All three raw heading benefits pass; exact Euler-rate
RMS benefit passes two of three. This is an executed but unaccepted intervention,
not an incomplete campaign. All helper activity requirements pass.

| Phase | Heading RMS N→T, degrees | Moving timed XY RMS N→T, mm | Final XY N→T, mm |
|---|---:|---:|---:|
| −1.0 | 78.26→9.43 | 19.66→33.82 | 3.11→81.93 |
| +0.3 | 96.52→22.87 | 18.07→24.14 | 11.77→56.99 |
| +0.9 | 94.45→23.61 | 20.08→27.01 | 41.91→26.11 |

Heading uses 3–45 s; moving XY uses 3–35 s. All moving RMS errors worsen.
Only +0.3 N passes the original four-condition final-2 s settling check; no T
does, and no case passes the version adding ≤10° heading error. −1.0 T is
almost stationary about 81.93 mm off goal. Final T heading errors are
5.41/17.68/7.46°. Better pointing does not establish a successful goal return.
Matched actual initial heading errors are .04292° and paired q/v agree exactly;
raw=command target lag remains zero. Old 45° native comparisons remain separate.

**Regressions:** −1.0 fails moving/peak/final XY and lean-RMS margins; +0.3 fails
rate-RMS benefit, moving/peak/final XY, acceleration and command-step margins;
+0.9 fails moving XY, acceleration, Euler-rate-error peak, normalized clipping
excess RMS and command-step margins. Any-channel clipping fractions N/T are
.100%/0%, 0%/.0889%, .200%/.2556%. Rare request magnitude still matters:
+0.9 normalized excess RMS rises .00670→.39975 and step peak 1.184→3.014.
All actually applied commands satisfy final caps. No post-result tuning occurs.

**Bounded posthoc finding:** Sources/inputs seal before selecting each case's
maximum normalized clipping excess and fixed ±25 ms context. In +0.9 T at
15.515 s, rolling shaft/shell-B references −74.107/+206.791 rad/s versus actual
+3.510/−7.594 enter LQR joint-rate errors. Corresponding motor corrections
are −17.740/+17.401 N m. Requested motors `[−18.290,.790,17.551]` N m clip
to `[−1.5,.6,.6]`; direct heading contributes only `[0,.127,0]` N m. Rolling
additive feedforward/preparation/fade deltas are zero. Full ledgers verify.
This identifies the algebraic command source; contact-map singularity, timing
and the complete physical cause are not established by this audit.

Native raw/feedback body-angular references are exactly zero in all six runs.
Motor-vector opposition between rate feedback/helper is descriptive only;
without physical yaw mapping it does not prove a causal yaw conflict. At 35/45 s,
−1.0 T helper is unavailable with both shells estimated loaded and lever≈.0138;
+0.3 T retains an eligible free shell and≈.07 N m helper despite residual error
(35 s held; 45 s emitted but unheld).
Loss of helper eligibility therefore cannot explain every offset.

**Evidence and checks:** Output seal
`8bacbf437eadc69eb4210f1c8f0d3d3f290ce437795da343b8f3a6aa5b2d892d`
binds all 48 case artifacts. All 83 source/17 input bindings remain unchanged.
Twenty-eight final evaluation functions pass, inclusive of earlier 27; five
reference and twelve runner/adapter functions are separately scoped. Seven
media functions include five reused/two new; six restore functions are reused.
No summed repository-suite claim. Preserve the draft evaluator docstring syntax
failure/correction alongside reference-loader and test-launcher setup history;
these are not failed physical episodes. Posthoc algebraic identities are not
additional software tests. Full-rate arrays, source snapshots, plots, full 45 s
videos and reproduction are linked in the I-75 record; large media remain in
its explicitly named companion bundle.

Two media processes fail only during post-encode random-seek decoder startup;
complete 901-frame streams already exist. Preserve failed stages/source/logs.
Exact resource cause remains unconfirmed. Distinct sequential single-thread
recovery decodes every frame and verifies all encoded bytes unchanged; no
rendering/physics/controller rerun. Final three-video QA passes 2,703 frames,
20 fps, 1600×960, 45.05 s encoded for saved 0–45 s, including the full goal
hold. Terminal helper is a logged unheld output. Root and media visual reviews
cover every phase at first/middle/final frames, with the same camera.

**Decision / limitation:** Retain original native N selected; T remains
experimental. Keep the positive heading result and negative tracking/stopping/
command results. This tests one bounded helper overlay with original zero-rate
LQR/translation-only allocation, not a fully coordinated planar-pose controller.
It neither disproves trajectory-facing heading nor classifies mechanical
holonomy. No new estimator, camera, solver work, hardware evidence or live
contact forecast is introduced. A coordinated reference intervention remains
proposed and untested.

**Archive verification completed:** All 503 bound compact files, all 35
members of the 114,886,138-byte raw/media bundle and all six explicit 50 ms
plot-only subsets verify exactly. The archived restore runs in a fresh isolated
fixture, recreates 33 result-owned raw/video payloads and the exact gain cache,
preserves an unrelated sentinel and installs no live source/plugin. Root also
independently verifies every compact hash/size and reviews plots/video stills.
Compact manifest SHA
`07d0a24392cda7fd289f1bef12a75d9b3fef8d9c78137728d3cd960265ca5fe2`;
bundle SHA
`a177600220f0d12d24b4ef38361d25341e284abfe5f583698f33bec8f01e5ccd`.
[Final archive/restore receipt](docs/iterations/2026-11-27/tangent-heading-control/archive_verification/receipt.json).

## I-76 / 2026-11-27 / analyzed, experimental not adopted: heading comparison across more trajectories

**Question / authorization:** User requests more trajectory comparisons and
hypothesizes that facing the desired travel direction may help more generally.
I-75 improved pointing but worsened moving timed XY RMS in all three S starts.
Keep that negative tracking result; broader coverage is a new experiment.

**Frozen design before outcomes:** Compare unchanged native N versus the same
I-75 trajectory-facing helper T, with original LQR/observer/contact estimation,
rolling/holding feedforward, preparation, gains and caps. Keep helper settings
.2/.06/.15 N m/.05 N m and original eligibility. No controller tuning. Native
LQR angular-rate references remain zero and rolling allocation translational;
this is still an overlay, not a coordinated planar-pose controller.

Three routes at the same fixed Mars origin `[-2.4,10]` m and rotation113°:
straight `[1.2u,0]`, quarter-circle `[.6sin(pi*u/2),.6(1-cos(pi*u/2))]`,
figure-eight `[.5sin(2pi*u),.25sin(4pi*u)]`. Quintic progress; straight/arc motion
32 s, eight120 s, plus3 s initial/10 s final holds. Eight starts/ends at the
crossing, with nonzero geometric tangent. Its longer duration keeps planned
heading rate within the same .35 rad/s/.5 rad/s² guards; no target smoothing.
Different lengths/durations are explicit, not a claim of identical difficulty.

Use phases−1.0/+.3/+.9, N/T each:18 new episodes. Each pair shares exact initial
q/v and starts facing its route's initial tangent. These are new paired baselines,
not replays of old S starts. Original map-only slope12°/relief80 mm/corridor.15 m/
feature clearance≥1 m screens apply separately at the fixed site before physics.
Preserve any failed setup and decide openly before proceeding; no outcome-based
site or setting selection.

**Acceptance fixed before physics:** Per pair raw-heading RMS≤max(.8N,5°) and
Euler-rate RMS≤max(.8N,.03 rad/s); absolute-floor passes are not called20%
improvements. Keep I-75 timed tracking/attitude/motion/command guards, add moving
nearest-full-path RMS≤1.10N+1 mm and peak≤N+10 mm, and require T four-condition
settling whenever N passes it. Timed error stays separate because the eight's
crossing can hide wrong progress in nearest-path distance. All nine pairs are
required for the broad screen; show every case and full holds, no winner-route
promotion. Completion remains separate from acceptance.

**Planning-stage status (retained):** New result-owned route/reference, runner/evaluation and map-only
fixture sources are being prepared. Reference/map sources and definitions will
freeze before their checks; physics/source/output seals precede outcome scoring.
No new physics, outcome or adoption yet. I-75 stays immutable. Evidence will be
tracked under the dated I-76 record, with raw/full media in a named local bundle.

**I-76 setup stage01 — completed, failed figure-eight map screen:** Straight
passes with48.08 mm relief /11.288° max corridor facet; arc passes66.26 mm /
10.668°. Eight fails111.37 mm>80 mm and12.385°>12°. DEM coverage/feature
clearance pass allthree. Preserve all original map reports, arrays, registration
and tested sources. No physics or controller outcomes have been read.

Initial reference preflight passes nine functions and all45/45/133 s grids;
all planned raw=command, certified eight rate.331891 and accel.288901 within
.35/.5. Twelve focused adapter/runner functions also pass, including reused
native identity with four included subtests. These are the original-origin
setup results, not later relocated-source results.

**I-76 setup revision02 — proposed before physics:** Translate only the eight's
planned origin by local `[+.5,0]` m rotated113°, placing both lobes along the
previous positive-forward footprint. Same site anchor, orientation, shape,
timing, heading guards, helper/controller settings and numeric acceptance gates.
Straight/arc stay fixed. This changes eight's initial terrain; comparisons remain
within each matched route/phase, not an isolated shape-only effect or equal
route difficulty. Retain stage01 failure and re-register/recheck map/reference/
runner sources as new stages before any physics. No automatic screen relaxation.

Pure evaluation source review also corrects metadata before physics: eight's
moving-window description was35 s instead of123 s (numeric window was correct),
and legacy descriptive-only settling text did not reflect the new conditional
four-condition preservation gate (arithmetic was correct). Preserve all drafts
and component snapshots; no numeric threshold or outcome-dependent change.

**I-76 setup stage02 — completed, same eight screen still fails:** The
translated eight has96.72 mm relief>80 mm and12.385° max facet>12°; straight/
arc retain their passing screens. Stage02 reference nine functions and runner
12 functions pass again (same function sets, not added to stage01 counts).
Preserve both failed placements, all arrays and source/protocol snapshots.
There are still zero new physics episodes or controller outcome reads.

**I-76 setup revision03 — proposed finite map-only placement scan:** Replace
the initial no-search setup plan before physics with one explicit fixed list of
figure-eight planned local offsets, in this order: `[.5,+.4]`, `[.5,-.4]`,
`[.5,+.8]`, `[.5,-.8]`, `[.5,+1.2]`, `[.5,-1.2]` m. Evaluate all six once
with unchanged screens and select the first passing candidate, not the lowest
terrain score or best controller outcome. Keep straight/arc fixed. Snapshot
scan source/protocol before any map arithmetic. After selection, register new
final route/reference/map/runner stages before physics; all prior setup stages
remain historical. No controller, heading cost, actuator limit, route shape,
duration or numeric acceptance-gate tuning is authorized by this setup change.

**I-76 finite scan completed / final prephysics domain revision:** All six
registered offsets fail unchanged moderate screens. Relief mm / max facet° by
fixed order:84.09/12.312,76.46/14.197,59.60/14.366,108.40/14.730,
81.36/15.652,108.81/14.730. Selection is null; no winning placement is adopted.
Stop map queries. Keep stage02 eight planned offset `[.5,0]`, origin
`[-2.595365564244637,10.46025242672622]`, as an explicitly **rough_stress**
route outside the80 mm/12° moderate screen. Straight/arc remain passing
moderate routes. Eight coverage/feature clearance still pass. This revises the
experimental domain before physics; it does not turn failed geometry gates
into passes. Record the original failed plan and the revised scope together.

The strict runner admits only this declared eight stress exception, keeps its
slope/relief pass flags false and requires straight/arc moderate pass plus eight
coverage/clearance. All nine paired controller-performance requirements remain
unchanged. No shape, timing, controller gain, command cap or numeric control
threshold changes. Different starting terrain/route difficulty limit across-route
inferences; N/T comparisons are matched within each route/phase.

**I-76 implemented / launched:** Final current-origin reference stage02 passes
nine functions; runner stage04 passes13 functions (8 reused adapter,4 runner,
1 reused real-controller identity with4 included subtests). Earlier12-stage
executions are included history, not additional unique functions. Final
34 evaluation functions pass, inclusive of earlier33; all18 actual Gazebo-env
preflights pass without constructing a plant. Media8 functions include7 retained
and1 new; six restore functions are retained, codec check separate and not added
to repository-function counts. Source reviews and metadata-only corrections
precede outcomes; original selected default stays unchanged.

Protocol SHA
`00f4428907829baccdaaca0feeeb8157399cb4761d5e1ff2fe018d22a45009ae`
binds86 control/runtime/runner sources and44 inputs, with unchanged original
flat gain bytes and Gazebo binaries. It explicitly registers45/45/133 s,
18 N/T cases, truthful terrain classes and all9 paired gates. Three isolated
processes run concurrently; all outputs will seal before campaign scoring.
Completion/acceptance remain pending at launch. Current tested source snapshots
are distinct from earlier failed-placement snapshots; no historical overwrite.

**I-76 additional descriptive audit plan (during campaign, before outcome
access):** Inspect every case's maximum normalized held clipping excess and
fixed±25 ms context, with explicit zero-tie/no-spike labeling. Reconstruct stored
LQR joint-rate blocks/direct helper/feedforward/support/preparation/fade/clipping
ledgers and actual/reference joint-rate extrema. No new Jacobian, contact
inference, physical-cause conclusion or acceptance criterion. Seal audit source/
inputs before fresh array reads after all18 outputs seal. This plan is not
misrepresented as a control gate registered before physics.

**I-76 media clarification during campaign, before outcome reads:** Preserve
earlier tested media sources, then distinguish planned visualization windows
from actual recorded windows, explicit episode completion and unavailable frames.
After an early end, only the last recorded pose can be frozen, with a red end
banner and capped pose time; no later simulation or actual goal hold is claimed.
Completed terminal outputs remain explicitly unheld. Final9 media functions
pass (7 retained I-75 plus2 I-76; all earlier8/9 stages included, not added).
This changes presentation metadata only, not dynamics, scores or control sources.

**I-76 first dynamic attempt — setup exception, unscored:** Preserve the entire
campaign/protocol under `results/tangent_heading_routes_20261127/failed_attempt01/`
with source snapshots and explicit logical-path relocation record. Twelve
straight/arc processes exit0; three eight processes throw a reference-domain
exception, and three remaining eights are explicitly aborted after that known
setup error (exit137; saved logs/provenance, unsaved in-memory states disclosed).
SIGINT/TERM did not stop those recorded experiment processes; narrowly targeted
SIGKILL termination is recorded. No physical-controller-failure claim follows
from those stops, and no first-attempt performance comparison is scored.

Trace and **time-only** partial-array diagnosis: saved clocks end at
122.99499999996063 s. The next clock122.99999999996062 is slightly before the
123 s motion endpoint, so the moving branch is selected. Expanded quintic
progress evaluates1.0000000000000009 (four ULP above1), and the strict geometric
parameter guard throws. This is floating-point cancellation at the endpoint,
not observed instability or an actuation failure. Original outputs seal SHA
`d7da4005b306359d1ae031ec657fb94e62390aafab469d2e3336d3c9279ca81c`.

**I-76 numerical correction plan:** Clip only computed quintic progress to its
declared mathematical `[0,1]` domain, with unchanged derivative arithmetic,
path geometry/timing, contact observer, gains, caps and performance gates.
Preserve pre-fix bytes before changing them. Add adversarial endpoint/accumulated-
clock contracts, re-register corrected sources, verify stored fixture geometry
is unchanged without new terrain queries, and rerun all18 fresh with one source
version. Do not pool the12 earlier recordings into the corrected comparison.
Define exact numerical replay against those12 and prefix replay against the
three failed partial recordings as correction verification, not an adoption
gate. The rerun must remain separate from original unsuccessful history.

**I-76 corrected attempt02 — implemented and launched:** Minimal range clamp
only; source patch/diagnosis is in runtime/development/endpoint_roundoff_fix_stage05.
Reference stage05 passes10 functions, including the exact observed-clock/ULP
regression (earlier9 included). Runner stage05 passes the same13 functions.
Final corrected evaluation passes34 at synthetic_stage02 (earlier34/33 included);
independent progress uses the same mathematical-domain clamp. No performance
threshold or contact/control law change.

Stored fixture carryforward checks show bit-exact zero difference in all1,601
XY/velocity/acceleration samples and seven ground points for every route. No DEM,
mesh or terrain query is repeated; original moderate/stress classifications stand.
Original failed sources/complete/partial/abort records remain unchanged.

Corrected protocol SHA
`53106cdb758d76436e04b747c9483c4081abcc7ec1f2a163ace90b58b82085c2`
binds86 sources/52 inputs and identifies corrected_attempt02. All18 fresh cases
launch three at a time, using the same phases/settings and exact original gain/
plugin bytes. Twelve first-attempt successful recordings are not pooled into
this comparison. Correction replay diagnostics are specified separately from
controller acceptance; no first-attempt controller performance is scored.

**I-76 accidental client interruption / resume:** User reports VS Code closed
accidentally. On resume, no campaign process remains active. Six corrected-
protocol straight recordings are complete and verified against case manifests,
summary/provenance, final logs and unchanged protocol/source/input bindings.
All six actual exit0 events had been observed in prior launcher tool stdout;
verbatim records and their origin are preserved, rather than inferring exit
codes from output files. Three arc runs stopped mid-recording with no saved raw
state arrays; preserve their source/provenance/scalar-progress logs separately
and disclose the lost in-memory states. Nine later cases had not started.

Resume orchestration and receipts live under
`results/tangent_heading_routes_20261127/review/client_interruption_resume_stage01/`.
Keep the six complete corrected recordings and run the remaining twelve with
the identical frozen corrected protocol53106cdb…85c2, gains/settings and source.
This is resumption of corrected_attempt02, not reuse of first-attempt outputs,
a physical-controller failure or a change of numeric acceptance criteria.
The eventual all18 seal binds the recovery evidence and all six observed old
exit statuses together with newly observed subprocess statuses. No performance
array is read or scored during recovery.

**I-76 corrected outputs sealed after resume:** All18 corrected-protocol process
exit codes are observed0 (six preserved prior launcher events plus12 resumed
subprocess results). Seal
`e5e65236947d7b1945c90b3a74a133f055495851d1938b42dacd0ac26602fc2a`
binds149 files; root independently verifies every file hash/size before release.
All data consumers receive release only after this seal. Canonical evaluation,
full media and separately defined correction/command diagnostics now proceed;
process success is not reported as controller acceptance or physical settling.

**I-76 canonical outcome — completed once after corrected all18 seal:** All18
actual episodes complete their full45/45/133 s schedules, finite/capped, with
valid held-command/prior-input history. All686 source/reference/state consistency
checks pass. This includes truthful registration of the eight as rough stress;
its original moderate terrain screens remain failed. **165/207 control checks
pass,42 fail; FAIL_TANGENT_SCREEN.** All9 T helper-activity conditions pass.
No outcome-dependent setting, criterion, trajectory or phase selection occurs.

| Route / phase | Heading RMS N→T, degrees | Moving timed XY RMS N→T, mm | Geometric path RMS N→T, mm |
|---|---:|---:|---:|
| straight −1.0 | 69.08→34.46 | 42.42→59.32 | 39.08→56.29 |
| straight +0.3 | 76.25→17.89 | 35.81→34.67 | 32.57→29.23 |
| straight +0.9 | 91.35→9.64 | 29.35→40.83 | 18.32→22.78 |
| arc −1.0 | 26.07→13.98 | 16.91→24.87 | 10.91→12.60 |
| arc +0.3 | 38.24→12.74 | 13.62→58.12 | 7.75→12.62 |
| arc +0.9 | 83.91→18.50 | 24.10→25.28 | 13.54→21.14 |
| eight −1.0 | 96.02→76.96 | 46.36→28.66 | 39.87→15.54 |
| eight +0.3 | 88.84→90.89 | 44.53→42.58 | 27.91→22.22 |
| eight +0.9 | 101.15→51.70 | 62.91→69.54 | 32.73→17.21 |

Heading RMS improves8/9, achieves20% benefit7/9; Euler-rate RMS improves7/9,
achieves20% benefit6/9. No pass relies on an absolute floor. Timed XY improves
3/9, geometric distance4/9. The eight improves geometric RMS at every phase,
with timed improvement2/3: real route-specific benefit. Straight improves1/3;
arc0/3. Eight−1 misses the fixed heading margin narrowly:19.846% reduction,
.147837° RMS above its limit; its other22 checks pass. Do not retune that gate.
Failures split18straight/14arc/10eight; no pair passes all23 checks.

Four-condition final settling occurs for N at arc+.9/eight+.3/eight+.9;
T at straight+.9/arc−1/eight+.9. Equal totals3each conceal two lost native
successes and two different gains. Only straight+.9 T and eight+.9 T meet the
additional≤10° raw-heading condition throughout that final2s; Nnone. T finalheading errors are
57.60/27.15/4.27° (straight),19.02/5.01/44.57° (arc),61.09/105.74/3.39° (eight).
Better average pointing is separate from correct final heading and stopping.

Straight−1 T has a substantial transient: peaktilt19.89°, XYspeed1.09 m/s,
50 ms acceleration14.12 m/s² and Euler-rate-error peak4.725 rad/s. Preserve it
in plots/full video. All actually applied commands remain capped. The unchanged
minimal overlay has useful figure-eight spatial benefits but is not accepted
as a general improvement; original native N remains selected. Full coordinated
yaw/rolling/LQR references remain unimplemented, not disproved by this result.

**I-76 correction reproducibility:** Twelve first-attempt complete recordings
match every79 stored numeric fields; three failed precision prefixes match all
73 stored fields and three truth prefixes all5fields. All1,182 field comparisons
match dtype/shape/raw array bytes, includingNaNs;487,909,608 bytes per side.
Current-only held-mask/truth fields on partials are explicitly listed. Original
partial containers were NOT in the first120-file launcher seal; a separate
42-input seal binds them before replay comparison. Earlier diagnosis reads only
time. Three unsaved aborted runs are excluded. This verifies the correction;
it is not extra software tests or a controller-acceptance result.

**I-76 command audit:** All18 maxima and fixed±25 ms contexts retained, all144
full-record algebraic identities verify (maximum residual2.665e−15). In straight
−1 N at20.585 s, rolling refs+26.056/−91.896 rad/s drive large joint-rate terms;
requests4.741/−.167/−7.190 N m clip to1.5/−.167/−.6. In straight−1 T at20.975 s,
references are ordinary(.544/0/.183rad/s); shell B's−7.272 N m request is
instead dominated by attitude/body-velocity feedback, while direct helper is
+.107 N m onA. Do not blame every new spike on large rolling references or
exonerate a closed-loop intervention merely because its direct term is small.
Eight maximum normalized request excess N/T improves7.367/.327,3.242/3.175,
5.503/1.973; selected+.3T/+.9T events do contain dominant joint-rate blocks.
The audit localizes algebraic demand, not full physical cause or singularity.

[Final I-76 record, all9 videos, six-page PDF, raw reports and reproduction](docs/iterations/2026-11-27/tangent-heading-routes/README.md).
Final media/immutable archive verification follows without changing sources,
metrics, default selection or earlier unsuccessful records.

**I-76 archive coverage correction — identified before final QA:** Initial
curation's small-file suffix set omitted `.jsonl`, and the raw collector did not
cover review-folder JSONL. The final149-file seal requires the verbatim recovered
launcher-status JSONL, so a subset-only successful restore would not prove
re-evaluation readiness. Preserve the original compact manifest/source and use
an explicit post-collection metadata amendment before final verification; retain
raw bundle/video/physics/metric bytes. Verify closure against **all149** sealed
outputs in the actual isolated restore, not only selected inventory entries.
This is archive metadata repair; no controller outcome or acceptance change.

**I-76 archive amendment completed before final QA:** Preserve the initial
manifest and unchanged1,180,265,241-byte raw tar. The explicit metadata amendment
adds both review JSONLs and18 canonical per-case model YAML snapshots (the latter
were omitted by a top-level-only case scan). YAML hashes match the sealed
prephysics provenance/config binding. The extended missing/corrupt JSONL+YAML
regression passes as one additional function, separate from7 retained package/
restore functions; no doubled stage count. Root independently verifies all3,633
amended compact file hashes/sizes and exact field set. Manifest SHA
`76ecf09b6a9a7fe46c5ddc9bc5d190ef6c522f56ecb94ceb7fea8bab80a4a638`.
Final actual-restore checks require149 sealed outputs+18 model prerequisites
and current registered result-owned tool inputs; archive QA is still pending.
No raw/video/metric/controller bytes change through this metadata amendment.

**I-76 final archive and actual restore — PASS:** Final compact record has3,633
bound files/129,468,477 bytes plus its manifest. All7,746 raw tar members verify
exactly;1,180,265,241-byte bundle SHA
`259932a1f79d03552535276a30c8e45ac5268d7d40870baf0def4d6cdfdd2643`.
Actual isolated restoration recreates7,744 result raw files, all compact files
and original gain cache; unrelated sentinel unchanged, no live code/plugin
installation. All18 explicit50ms subsets match original arrays/indices, with
actual terminal retained. Root independently checks every compact hash/size
and exact manifest field set.

Additional actual-restored closure verifies every149 sealed output plus18
prephysics-provenance-bound model YAMLs (167 unique essentials), both amended
JSONLs and223 registered result-owned producer inputs. Initial compact manifest,
metadata omission/correction source/receipt and one added regression remain
recorded. Builder/raw/video/metric/controller bytes stay unchanged. Earlier
failures, aborts and client interruption are retained; no post-result candidate
promotion. [Final QA](docs/iterations/2026-11-27/tangent-heading-routes/archive_verification/receipt.json)
and [restored input closure](docs/iterations/2026-11-27/tangent-heading-routes/archive_verification/closure/receipt.json).

## I-77 / 2026-11-27–28 / analyzed, baseline retained: deviation causes

**Question:** What initiates the selected original baseline's departures: inferred
contact, rolling allocation, feedback/reference design, transition preparation,
or another active component? Return to native N; no heading-helper promotion or
new estimator/controller tuning. Distinguish deviation onset from later balance
reactions and command decomposition from physical causation.

**Conditions and comparison:** Unchanged selected hardware-mode LQR, momentum
observer, inferred geometry, least-squares rolling feedforward, preparation and
original final caps; HEAD `3155d7af9dcfa6801a09e837f6566f1f15aa31b0`.
Begin with I-76's nine sealed native recordings. Primary event is straight
−1.0 rad around 20.585 s and its subsequent departure; straight +0.9 rad is a
smaller-deviation comparator, not a deviation-free control. Separately inspect
the late eight −1.0 rad departure. Preserve I-76's map/route distinctions,
measurement boundary and instantaneous-pressure-truth limitations.

**Planned evidence:** Fixed onset definitions and event windows; exact-state
reconstruction of the active rolling map; chronological command/contact/motion
ledgers; active-component source audit. Each analysis registers source and input
hashes before numeric reduction. Simulator truth is evaluation-only. If these
cannot establish causality, use a narrowly isolated, registered same-prefix
physical intervention with baseline replay validation; no broad trajectory
campaign. No new physics or controller changes have been performed for I-77 at
this registration.

**Status / decision:** Investigation in progress; no new cause established or
candidate accepted. Retain earlier unsuccessful approaches and existing known
allocation/preparation failures. Do not assume they explain every departure.

[I-77 scope and forthcoming evidence](docs/iterations/2026-11-27/baseline-deviation-cause/README.md).

**I-77 registered causal follow-up, before new physics:** Saved-state rolling
reconstruction now reproduces both 9,001-row straight −1.0/+0.9 native histories
bit-for-bit, including loads, point and rolling references. At 20.585 s −1.0,
the scaled map condition is 571.82 and its two active directions differ by
0.389°. The last-solve pressure-point substitution remains ill-conditioned
(383.97); point separation is 0.140 mm and support agrees on shell B. This
establishes reference amplification, not yet its physical contribution to the
later departure. Seven >20 rad/s reference rows occur from 20.430–20.585 s.

Register three short 24 s Gazebo diagnostics using the original I-76 straight
−1.0 native initialization: unchanged replay; replace only feedback joint-rate
references at row 4117 (20.585 s) with native row 4116 values; and clip only
feedback joint-rate references to ±5 rad/s for rows 4080–4129
([20.400,20.650) s). The number 5 is the existing allocator normalization scale,
not a claimed motor rating. The latter removes the cluster's oversized targets
while retaining position/body-velocity references, angular-rate feedback,
observer, normal, gains, raw allocation/cache/nominal integration, feedforward,
preparation and final caps. No contact oracle or physics change.

Require exact saved native prefix and matched-control reproduction. Compare the
state at 20.650 s before release acts, original peak time 22.635 s, and the 24 s
diagnostic endpoint. Separate release/closed-loop-history effects from direct
first-hold effects. These are truncated causal probes, not complete trajectory
trials or controller acceptance tests; production defaults remain unchanged.

**I-77 contact-timing follow-up registered — 2026-11-28:** The late eight's
near-path interval at 98.690–99.175 s still has velocity error; the last jointly
small position/velocity/attitude interval ends at 96.160 s. Desired-up motion
starts at 96.150 s and becomes rapid before the larger velocity mismatch. The
saved nearest-centre DEM tangent is not an oracle contact normal and changes
at different times. Do not infer observer lag/error from that proxy alone.
Register one additional unchanged-native eight prefix through 97.500 s, recording
all raw 1 ms bridge contacts/states over [96.000,97.500) s with the original I-55
recorder. No control intervention or solver changes. Require bit-exact equality
of all shared I-76 precision fields for the shortened prefix, except its
explicitly shortened terminal held-command mask. Compare aligned five-millisecond
signed contact wrenches, contact geometry and observer-derived reference motion.
This is a contact/controller diagnostic, not a return to solver tuning or a
complete 133 s trajectory experiment. Wrapper source and inputs are frozen before
physics; prior three straight diagnostic arms remain unchanged.

**I-77 straight causal result — 2026-11-28:** All three 24 s diagnostics finish.
Independent verification matches all 79 shared precision fields of native replay
through 24 s, with the declared terminal-held-mask exception. Treatment prefixes
and first-active states/native-feedback inputs reproduce exactly. The cluster
window changes 43 reference/applied rows (including moderate requests), not only
the seven original >20 rad/s spikes. Geometric peak/RMS over fixed 20.4–24 s:
native **148.934/108.244 mm**, one-pulse **150.665/109.095 mm**, cluster
**21.979/16.858 mm**. At the original peak time 22.635 s the errors are
148.934/149.544/18.773 mm. At 24 s: 98.211/95.334/7.415 mm. Preserve the adverse
primary endpoint: at 20.650 s cluster geometric error is slightly worse,
12.507 versus 11.995 mm. The preceding 20.645 s reference is already unclipped,
so release at 20.650 does not introduce a new direct cap-switch step.

This confirms a causal contribution from the selected feedback-reference window
to the later departure in this case; removing the single largest pulse is
insufficient. Later observer/contact/control histories can differ through actual
motion. The diagnostic does not establish a general solution, a motor rating,
full-route improvement, or that allocation explains every departure. Defaults
remain unchanged. Three scoped synthetic hook functions pass; repeated stages
are not added. Preserve the failed interpreter-path test setup and its correction.

**I-77 aligned contact result / final eight probe registered — 2026-11-28:**
The unchanged eight prefix reproduces all 79 precision fields through 97.5 s
(terminal mask exception); 1,500 substeps over 300 holds have no failed holds.
Aligned physical contact forces genuinely change; their same-filter intrinsic
direction matches the native observer to max 0.02345° / RMS 0.00974°. Thus the
fast desired-lean motion is not explained by an invented observer wrench in
this window. Pressure-weighted actual normals switch between terrain faces.
Their geometry, filtered equivalent direction and nearest-centre DEM proxy are
distinct quantities. Keep that result separate from causal attribution.

To isolate reference response from direct terrain forcing, register one final
eight diagnostic prefix through 97.5 s: hold only the raw attitude quaternion
passed to native feedback at its saved 96.395 s value for [96.400,96.900) s.
Current-yaw handling and the derived shaft-error formula run normally with that
attitude; normal/support torque, raw rolling references, observer, gains,
preparation, fade and caps remain native. Primary state endpoint 96.900 s is
before release acts; 97.500 s is secondary. Compare error to the same untreated
native desired-up direction separately from the held target. No controller
adoption, physics/solver changes or additional broad campaign.

**I-77 prephysics horizon amendment — 2026-11-28:** Before the attitude-hold
source/protocol are frozen or any candidate arrays exist, extend only its
diagnostic stop from 97.5 to 103.0 s to include the original 102.135 s late peak.
Preserve the 97.5 s proposal source/protocol. Intervention and primary 96.900 s
pre-release / secondary 97.500 s endpoints stay unchanged; add 102.135 and
103.000 s comparisons against sealed original I-76 native N. The native
97.5 s recording already validates the unchanged source/instrumentation prefix.
No additional branch or post-outcome horizon selection is authorized by this
amendment; a 103 s diagnostic is still shorter than the 133 s nominal route.

**I-77 final attitude-reference result — 2026-11-28:** The single amended
103 s arm finishes with observed exit0. All 79 pre-intervention fields and
inclusive first-active state/observer/reference/gain inputs reproduce exactly.
Independent reconstruction verifies all 20,601 untreated/used errors, velocity
references and LQR terms; exactly 100 control rows hold the quaternion. The
first physical effect follows the first changed command by one row.

At primary 96.900 s before release acts, geometric error slightly worsens
5.924→6.898 mm; at 97.500 s, 28.534→31.072 mm. Later the original 102.135 s peak
is 316.714→59.372 mm, and 103 s error is 223.483→47.485 mm. Geometric peak/RMS
over fixed 96.4–103 s changes 316.714/142.194→62.191/44.979 mm. The early
attitude-reference treatment followed by release therefore influences the
departure. A 0.491 N m release shaft step remains; holding and release are not
separately isolated, nor are normal filtering and zero angular-rate reference.

Keep all attitude denominators: at 96.900 s treated error is 0.607° to the held
target, 2.942° to the saved original-native target, and 0.416° to its current
branch-local untreated target (native 0.420°). At 103 s the treated saved-target
error is 7.940° but current branch-local target error is 0.020°. The former is
not automatically a balance failure and the latter is not robust acceptance;
physical/contact histories and normal-derived targets diverge. Keep original N
selected. Five targeted physics diagnostics finish; no full 45/133 s route
acceptance or general controller fix is claimed. Earlier failed guards remain.

**I-77 verification and preservation:** Three scoped hook functions pass;
repeat stages are not added and no full repository-suite claim is made.
Preserve interpreter-path contract setup failure, velocity-report Path/string
bookkeeping failure, reference-attribution equilibrium-anchor setup failure,
prephysics hold-horizon/gate corrections, and the independent verifier's
≤5.56e−16 operation-order mismatch. The last is an analysis-only strict-byte
failure, corrected without repeating physics. All 40 independently calculated
hold endpoint scalars match the producer report exactly.

The verified local raw bundle has 2,088 members / 283,450,221 bytes, SHA256
`6e6224f201e72a46b9400c533c59b639ea1ba09b1df3dbe0c4e865c5685e8006`.
Generated workspace assets are explicitly excluded; source/config/model metadata
and every new diagnostic array remain included, with I-76 inputs a separate
prerequisite. Compact curation first included three index-linked reports only
inside its verified metadata archive. Final link QA adds exact direct copies,
preserves the first manifest, and leaves all raw/archive/science bytes unchanged.
The final compact manifest binds 193 files plus itself; all 32 local Markdown
links in the cause-report subtree resolve. Updated presentation notes,
teammate handoff and standalone ChatGPT context retain the causal findings and
their limits. [Final report and evidence](docs/iterations/2026-11-27/baseline-deviation-cause/README.md).

Final review also verifies all 193 evidence files against their staged Git blobs,
all 199 local links across the updated notes/context/handoff, the raw bundle
hash, and every registered I-76 source hash. Production-source diff is empty.
The preserved CSV uses CRLF; the whitespace check explicitly permits CR at EOL
while retaining the other whitespace checks. Its staged bytes match the seal.

## I-78 / 2026-11-28 / completed, analyzed, not adopted: managed path progress

**Question and causal limit:** The user authorizes trying managed path progress
and asks whether it caused the baseline problem. I-77 demonstrates that selected
reference interventions influence later departures. It does **not** establish
that the advancing nominal clock is the root cause or that retiming will solve
them. Test that hypothesis without changing LQR, momentum observer, native lean
generation, raw rolling inverse, support feedforward, preparation or final caps.
Keep prior I-17–I-21, I-43, I-51 and I-56 regressions visible.

**New change:** A result-owned causal virtual clock τ traverses the unchanged
I-76 straight path. Its rate λ lies in [0,1], with no positive floor. References
are coherent: p=g(τ), v=g′(τ)λ, a=g″(τ)λ²+g′(τ)λdot. A bounded two-stage scalar
cascade makes rate and acceleration continuous when its target changes; the
existing initial 3 s hold stays exact. Clock arrival at 35 s means the original
32 s reference traversal has finished, followed by a real 10 s goal hold.
Maximum physical horizon 75 s. This changes reference progress, not only a speed
setpoint while the old timed position continues advancing.

**State-based policy proposed before physics:** One private, nonintegrating
native-controller clone evaluates the full-speed reference at the current
virtual position and current measured state/history. It supplies raw joint-rate
demand, full native requested-command demand, and current inferred geometry.
The target clock rate is the minimum of one, a load-weighted 2D authority metric
divided by 0.15 m/s in native column-scaled units, 5 rad/s divided by nominal
joint-rate demand, and 0.85 divided by normalized total requested-input demand.
These are declared simulation-design parameters, not motor ratings. Mean
authority can conceal per-contact incompatibility; log that limitation and the
native stack separately. Cascade time constant 0.10 s, rate bound 4 s⁻¹,
integration substep ≤1 ms. Register the new target after advancing the old held
target. Preserve exact native references before the first actual slowdown.

**Important limitation:** This is a reactive progress prototype with an exact
current-state hypothetical command probe, not a certified predictive constraint
governor. Smooth slowing cannot instantly remove an already present reference
spike. Actual requested demand during braking can still exceed limits. One live
observer/controller update per held command; private trial updates are separate
and never feed back their history. No private physics, truth contacts or terrain
queries enter the governor. No blanket torque slew or new tilt shaper.

**Conditions / comparison:** Start from `9f7cfc87b9a5b12f45c0a0158fda0f5dcb8c73f3`.
Same Gazebo/DART Mars straight, origin [−2.4,10.0] m, yaw113°, phases
−1.0/+0.3/+0.9, fixed flat gain bank and [1.5,.6,.6 N m,.3,.3 m/s] caps.
Register six episodes: three fresh native45 s replays and three governed
arrival+10 s episodes, at most75 s. Native must reproduce all79 I-76 precision
fields exactly. Freeze source/input/plugin/gain hashes and numerical gates
before any new physics. Preserve every failed setup/run and source correction.

**Predeclared outcome checks:** Compare full-path geometric peak, progress-
weighted RMS and time RMS, physical goal convergence, balance/rotation/speed,
absolute clipped seconds and fractions, command steps, and completion time.
Old-clock position error is secondary schedule lag. All three governed cases
must complete and converge, without regression of native settling successes.
Fail a continuous5 s unfinished-traversal interval with Δτ<0.05 s while physical
goal distance remains >20 mm; report geometric low progress separately to avoid
calling normal quintic endpoint slowing a stall. Lead −1 peak must improve20%;
other precise nonregression margins will be in the frozen protocol. No result-
dependent threshold, phase, horizon or target changes; no automatic adoption.

**Status / decision:** Proposed implementation and preflight only; no I-78
physics, performance result or accepted candidate at this registration.
[I-78 record](docs/iterations/2026-11-28/path-progress-governor/README.md).

**I-78 implementation / prephysics registration:** Ten core clock contracts,
seven metric contracts and six runner/probe contracts pass in their final
scopes; earlier/repeated stages are included rather than added. Preserve the
metric strict-boundary float-subtraction failure, prephysics syntax drafts,
partial-terminal-mask refinement and draft-metadata syntax correction.
No earlier I-78 physics was run. The frozen protocol binds100 sources and66
inputs, SHA256 `cf868e800031bee3dc8f503269dffdd461067feff6fdf4bf33bd5e417a0fb112`.
One six-job serial launcher starts at06:05:30 UTC, observing actual return codes.

**Analysis-only structural correction declared before candidate outcomes:**
Peer review identified that the first evaluator used `.all()` on a deliberately
conditional full-probe-identity flag. Native has no probe and active governed
references differ from the nominal full-speed probe; unchecked flags are
correctly false. Keep every registered file unchanged while physics runs.
A separately named evaluator gates equality only where checked, asserts that
the check mask matches reference equality, and retains reference-independent
sensor-stage checks for G. It also resolves the protocol-subdirectory base path.
Freeze this correction before candidate outputs are read, without changing any
numerical performance criterion or runtime source.

**I-78 completed result:** All six registered Gazebo/DART episodes exit zero.
Native runs finish45s; G runs finish45.985/45.600/45.005s, each first emitted
completed-reference sample plus a full ten physical seconds. No stall or native
physical-failure flag occurs. All three N replays match every one of79 original
I-76 precision arrays. The campaign output seal binds230 files, SHA256
`ca37d68ed52506607313b3887043d98db544f1e0ece96ab9ddfd8496964adeb3`.
No production controller, default, input bound or runtime source changes.

| Phase | Finite-path peak N→G | Progress-weighted RMS N→G | Added reference travel time |
| --- | ---: | ---: | ---: |
| −1.0rad | 148.934→102.033mm | 49.971→33.952mm | .985s |
| +0.3rad | 124.601→124.421mm | 42.868→39.715mm | .600s |
| +0.9rad | 59.718→59.205mm | 21.299→21.222mm | .005s |

All180 setup checks pass. **80/82 fixed performance checks pass; candidate
FAIL_PROGRESS_SCREEN.** Both failures are+0.3: absolute tilt9.396590→9.969799°
against9.896590° limit, planar speed.181902→.228362m/s against.210093m/s limit.
All six satisfy final2s position/speed goal convergence, but only G−1 satisfies
the four simultaneous position/speed/rotation/attitude settling conditions.
The remaining runs retain rotation. Reference completion and physical settling
are reported separately, not substituted for each other.

**Learning / residual demand:** At−1, any-channel clipping time falls.680→.240s,
largest joint reference91.896→66.131rad/s and normalized request peak11.983→7.821.
The clock reduces demand without making it feasible. Minimum G rate is
.2851/.5242/.9862. Authority or total-command pressure determines slowing; the
joint-rate factor never wins the minimum in this campaign. Those declared
normalization scales are not identified hardware limits.

At+0.3, speed peaks19.730s with reference speed only.038691m/s, rate.550877,
rate derivative+.010129/s and no same-row clipping. Tilt peaks20.070s during
reacceleration, rate.740825, derivative+1.115156/s, reference acceleration
.077850m/s² and third-actuator request−.659413Nm clipped to−.6Nm. Estimated
support switches at changed times after physical trajectories diverge. These
are posthoc associations; truth-label misassignment, one instantaneous governor
shock or the complete physical cause has not been isolated.

**Analysis / verification history:** Keep the original registered evaluator and
all prior failed/repeated contract stages. Separately registered stage02 also
handles first-arrival floating-point sampling: a reference at35s can first be
emitted at35.005s, without extending budget or altering the actual10s hold.
Four new analysis contracts cover conditional-mask and boundary behavior; no
numerical performance gate changes. Final scoped contracts remain ten clock,
seven metric, six runner/probe, four new analysis and three presentation
contracts; these scopes are not a full-repository suite or counts of new runs.

One independent raw-data audit reconstructs564 scalar leaves and all82 gate
decisions, maximum difference1.79e−15. A second independently reconstructs78
selected scalars and39 comparisons, maximum difference1.11e−16. They confirm
the same two failures, not additional physics. The all-case native command
ledger closes54,324 recorded control observations. Reports bind source/inputs.

An independent agent's prose mistakenly said G+.9 never retimed; its original
saved report was correct. Direct sealed raw checks verify reference/applied
divergence at19.815s, state divergence at19.820s, minimum rate.986156 and dense
delay4.630991ms. Independent finite-line peaks equal canonical values. Preserve
the reporting correction; no physics, verifier source or score was changed.

**Decision / causal limit:** Original N remains selected. I-78 improves the−1
departure about31% but not the other peaks and fails nonregression. It supports
a reference-generation contribution, not a sole-cause advancing-clock claim,
general stability guarantee or automatic parameter-tuning recommendation.
Keep earlier allocator/tilt/reference/slew regressions visible. Retain this
isolated candidate and the unsuccessful result for presentation.

**Evidence:** [I-78 report, plots, PDF and three full videos](docs/iterations/2026-11-28/path-progress-governor/README.md).
Compact evidence binds152 files plus its manifest (9.41MB), including an exact
source/metadata archive of1,543 members. Streamed archive contents and every
copied file verify by SHA256. The separate15,603,422-byte local visual bundle
has SHA256 `92b955df59829fc33dc3e96614392b67d3939520c9cb99f93a6444ba72f23784`.
Videos show shared physical time at1×, explicitly frozen ended panels, recorded
Gazebo/DART physics with MuJoCo visuals only. Large arrays/media remain local;
dated presentation notes, teammate handoff and standalone ChatGPT context are
updated through I-78. The report gives sealed-data evaluation commands and
the full evidence bundle/prerequisite inventory.

**I-78 final preservation closure:** After the initial152-file compact capture,
retain its manifest and append exact final full-bundle metadata. The final
compact manifest binds159 files plus itself. The local full evidence archive is
172,744,969bytes /1,962 fully stream-decoded, SHA256-verified regular members,
digest `31a82810e8981312ae79e2fb9d781fb0cef55f21f62aaedec231e782a0fa369e`.
It includes the three original I-76 replay inputs and six new precision/rollout
pairs, final audits and media. Explicit omission inventory lists3,047 paths;
rebuildable assets/environment and unrelated credential files are excluded.
Final100-source/66-input/230-output checks pass. Three separate pure archive
selection/member-integrity contracts pass. No physics, scores or source archive
is changed by this packaging amendment.

Final repository QA resolves376 authored local links, verifies all159 compact
evidence files against staged Git blobs, independently hashes the full raw
archive, and rechecks every100-source/66-input protocol binding. Production
diff remains empty. A standard whitespace check flags an extra EOF blank line
in one immutable tested `run_loop.py` snapshot; retain its exact hashed bytes
and run the remaining whitespace checks with only that snapshot excluded.

## I-79 / 2026-11-28 / reviewed, validation proposed: terrain-change hypothesis

**Question:** The user suggests a sudden slope invalidates motion-based contact
preview and causes false contact. Review existing evidence before adopting this
cause. No new physics, controller/estimator change, tuning or acceptance trial.
Native N from `a1339b07a8a3b20da248a494eda73a1bb01fe84c` remains selected.

**Scope/change:** Read baseline source and I-77 evidence; preserve a small
retrospective extraction bound to ten input/source hashes and five fixed prior
timestamps. This copies prior values, not an independent physics reconstruction.
Separate wrong future preview, current support/normal timing, and controller
response to an accurately observed physical change. Conditions stay original
I-76/I-77 Gazebo/DART straight−1/eight−1, inferred contact boundary, exact
simulated body state, 5 ms control and unchanged caps/gains.

**Evidence:** Preview extrapolates constant current velocity for120ms over a
frozen observer-derived plane and blends incoming preparation; it does not
declare current loaded support. A sudden unseen slope can invalidate that
forecast. Current support is inferred separately from interval wrench and
known geometry. Existing eight96–97.5s pressure normals change rapidly; observer
direction agrees with same-filter physical interval-wrench direction within
.02345° maximum, whereas the final filtered normal differs from instantaneous
pressure normal by up to6.076°. At96.4s the latter gap is5.025°, desired-up rate
84.315°/s versus actual~.46°/s. Selected rows remain shellB. Real contact change,
filtering and demanding balance response remain plausible without false family.

Straight20.585s has correct family and.140mm point discrepancy; pressure-point
substitution still leaves condition383.97 and large opposing references. Do
not attribute all deviations to a wrong point. Rapid solver-normal change also
does not by itself prove a terrain-facet boundary; the saved centre DEM tangent
is only a proxy.

**Limitation / decision:** Existing I-76/I-78 precision saves preparation
weights/deltas but not full original target horizons/margins/gaps/speeds. No
matched past-preview versus future-physical-contact ledger exists in the
reviewed evidence. The full chain sudden slope→wrong preview→departure remains
unverified. Keep baseline. Propose a short unchanged-native instrumented replay
first, then a preparation-only causal intervention only if the ledger supports
it. Neither is run in I-79. Prior I-41/I-45 prediction limitations concern other
episodes and are not proof for these cases. No tests or simulations are rerun
for this documentation/evidence review; validate input hashes, links and copies.

**Evidence/reproduction:** [I-79 review and proposed diagnostic](docs/iterations/2026-11-28/terrain-contact-hypothesis/README.md),
exact source, manifest and extracted existing values. Local extraction source:
`results/terrain_contact_hypothesis_20261128/review.py`. Prior archives and
reports remain unchanged.

I-79 final QA verifies all ten input hashes, the four preserved extraction/
binding files and366 authored local links. Staged whitespace checks pass;
production-source diff is empty. These are evidence/documentation checks, not
new simulation or repository-suite passes.

## I-80 / 2026-11-28 / analyzed: supported slope descent at the user's frame

**Question:** User points to I-76 eight−1 native/left panel at101.500s: it looks
like rolling off a slope, without visibly wrong commanded velocity. Characterize
the motion before calling it a false contact or wrong action. Start revision
`827c2c7541c031c9f32a01a94aada2f49b87a274`. No new physics, controller change,
tuning or acceptance trial; original native N remains selected.

**Scope/conditions:** Decode exact original Gazebo/DART comparison video and
read original eight−1 N precision/rollout around99–103s; query the retained
Gazebo collision OBJ with actual centre/pressure-mean points over100–102.5s.
Same I-76 rough-stress route, yaw158°, origin[−2.5953655642,10.4602524267]m,
5ms control/1ms physics, inferred controller contacts, exact body state, original
gains and[1.5,.6,.6Nm,.3,.3m/s]caps. This is not the I-78 straight episode.
Bind sources/inputs before each retrospective reduction; no prior evidence edits.

**Observed motion:** At101.500s mesh slope8.644°, actualvz−.073419066m/s and
gradient(h)·vXY−.073419647m/s agree closely; XY motion is16.313° from downhill.
Wheel-centre height drops33.919mm while the underlying DEM drops32.495mm over
100–102.5s. Model XML confirms root origin is wheel centre. All801 saved99–103s
samples retain positive pressure10.282–42.818N; shellA has17.407N at the frame.
This supports rolling downhill rather than demonstrated sustained free fall.
Sub5ms unloading is not ruled out; these are sampled last1ms solve records,
not continuous impulses. Centre acceleration is not whole-system COM acceleration.

The actual pressure-mean facet changes around101.550s from8.644→4.813° slope,
normal rotation7.229°; mesh height stays continuous. The100.835s first-clipped
command marker has no simultaneous pressure-mean facet change and
pressure lies on beltA. A visible nearby edge is not established as the first
disturbance. Timed error100.5/101.0/101.5s is44.819/77.441/201.677mm. Earlier
I-77 disturbances and residual motion remain relevant.
The clipped-command marker is not an independently identified instability onset.

**Additional control detail:** ActualXYspeed at101.5 is.5032m/s versus desired
~.0219; worldZrotation−199.9°/s. At101.495/.500, pressure is shellA but inferred
support beltA; requested belt speed−1.966/−1.923m/s clips−.3. At101.505/.510,
inference switches shellA; motor request−5.020/−4.516Nm clips−.6. At101.515
inference returns beltA while pressure stays shellA. Gain rows change with
routing. Point disagreement at101.5 is only.496mm. Family differences52/801
are instantaneous pressure versus filtered interval inference, not a clean
observer-error count or proof of harmful allocation. Wider pressure also changes.
Current commands act after the displayed state; correction may react to motion.

**Outcome/limit/decision:** Label as loss of path tracking during supported
downhill motion, accompanied by rapid rotation and saturated correction. Real
descent is verified; gravity-only cause, false-preview cause and wrong-command
cause are not. No force/actuator/gravity work decomposition or causal intervention
is performed. Keep baseline. Proposed follow-up: unchanged-native fine contact/
interval-wrench/preview ledger around100.75–101.65s, then an isolated intervention
only if warranted. Neither is launched here; I-79's proposal remains unexecuted.

**Setup preservation:** Terrainstage01 repeatedly rebuilt a250k-vertex array,
was explicitly terminated with observed143 and produces no science report.
Preserve exact failed source/registration/receipt; stage02 caches the array once
with unchanged queries/windows. Actual-pressure-facet follow-up is separate
stage03. Global ffprobe127 is handled with installed imageio/packaged FFmpeg;
eight original frames decode successfully, no new poses/physics. These are
analysis setup errors, not robot failures. Support/motion/plot/routing/terrain
stages preserve hashes/source and remain closed.

**Evidence:** [I-80 report, exact frames, plots, PDF, ledgers and reproduction](docs/iterations/2026-11-28/slope-edge-review/README.md).
Large original I-76 rollouts/mesh/video remain separately identified local
prerequisites. All new compact reductions/sources/frames are preserved. No
repository-suite or new physical-trial count is claimed.

I-80 final QA verifies40 copied evidence/source/frame files (6.38MB),13 unique
bound inputs and373 authored local links. Whitespace checks pass and production
diff remains empty. These are read-only evidence checks, not new physics or
software-suite test counts.

## I-81 / 2026-11-28 / completed and analyzed, baseline retained: instrument slope response

**Question / authorization:** User approves proceeding with the short unchanged
baseline replay to distinguish correction routing, physical contact/observer
timing, limited actuation and balance-target response. Keep gain-scheduled LQR,
momentum observer, contact feedforward, native preparation and applied limits.
No new force controller, estimator replacement, terrain camera or default change.
Initial source revision `979932b8a4ead8e713f176c6db6ef3cbfaf57c3f`.

**Planned conditions:** Original I-76 eight−1 native N, same Gazebo/DART Mars
rough-stress path/gain bank, yaw158°, origin[−2.5953655642,10.4602524267]m,
exact simulated q/v and inferred controller contacts. Nominal path133s;
diagnostic stops102s. Record every physical1ms contact solve over100.50–101.80s
while retaining original5ms held control. Focus preview anchors100.75–101.65s;
their ≤120ms future horizon fits inside the recorded contact window. Exactly
1,300 substeps/260 holds,261 full preview/controller snapshots and20,401 native
precision rows are expected. No goal/full-route acceptance is claimed.

**Implementation boundary:** Reuse the unchanged I-77/I-55 substep recorder,
splitting run(5) into five run(1) calls only in-window. Save full native preview
targets, selected horizons, plane, q/v, prior/new commands, returned diagnostics
and observer/filter state after one original native call. No extra live update,
second preview, state reset or future-truth input to control. Bound all exact
sources/inputs/plugins before physics. Require all79 original precision arrays
to match byte-for-byte through102s, except the explicit final unheld-command flag.

**Analysis registered before new outcomes:** Align five completed contact solves
with the next observer update; keep all signed/admitted/native-filter wrench
sums separate. Compare native observer filtering with equally filtered physical
interval wrench seeded from the native filtered state at100.5s, with no fitted
delay. Distinguish instantaneous pressure, prior5ms pressure means/occupancy and
filtered inference. Compare each past preview target with later physical contact
samples, preserving horizon rounding and the difference between geometric
exposure and actual load onset. Log actual requested/applied effort, force,
motion, normal/lean changes and routing without equating correlation to cause.

**Current status:** Harness/analysis/independent verifier implementation and
contracts only. No I-81 physics or result at this entry. An unchanged trace is
a diagnostic, not proof of static holding capacity or a causal intervention.
Local evidence root: `results/slope_response_trace_20261128/`.

**I-81 prephysics closure / launch:** Six focused runner contracts pass. A first
unsealed pytest attempt auto-loads unrelated ROS launch-testing plugins and
fails on missing lark before test collection; retain source/output and correct
only the test environment with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. Analysis has
nine final pure contracts, including COM kinematics (the prior eight are included,
not added). Independent runner review approves unchanged-command/preview/observer
ordering and read-only export. A verifier compile draft has a parenthesis error;
preserve it and correct before freeze. No physics at those setup failures.

Frozen protocol SHA256
`dc916da7831c5930a3f2dbd838f076c812acde3555bbcfc4dbbbd5cec51fbfa8`
binds94 sources and59 inputs, including unchanged I-76 source/input bindings,
native recordings and the saved model XML. Both independent verifier sources
are frozen. Gazebo-environment preflight passes. One separately source-bound
launcher starts the102s prefix at07:45:52UTC, recording its actual process return
code and stdout. No performance, completion, parity or causal result is claimed
while it runs. Later main-analysis wrappers are new separately registered files;
the numerical definitions/core remain fixed before physics.

**I-81 completed replay / integrity:** One native102s diagnostic exits zero.
All79 original precision fields match20,401 rows byte-for-byte, except the
explicit final unheld-command mask. Capture has1,300 physical substeps,260
completed holds and261 full native preview snapshots. One live controller,
observer update and preview per control sample; no physical intervention or
source/default changes. Original route133s remains unfinished by design, not
a goal/full-route acceptance. Root output seal binds227 files, SHA256
`c38602c73d4167c837a153619c37f963d72a1a201c80fbff89d2ed61132507aa`.
All94 source/59 input bindings and full case manifest remain unchanged.

**Material finding:** At completed100.900s, physical beltA contact adds
**+10.598N downhill**, model gravity+3.234N, sampled total+13.833N, matching
whole-COM momentum projection+13.828N. The held command was issued100.895s:
correct inferred beltA, actual beltA pressure, requested belt speed−.889m/s,
applied−.300m/s and preparation deltaZERO. Roll/pitch LQR contributes−.452,
bodylinear−.198, bodyangular−.164 andXYposition−.078m/s to that belt request.
These are algebraic blocks of one coupled controller, not independent causes.
At101.000s ground adds+7.330N (beltA+9.686, shellA−2.356), gravity+2.966N;
preceding belt request−.918 clips−.300 and preparation is again zero.

This rejects a gravity-only description of these pulses; misassignment or an
incoming-preview failure alone cannot explain them. It does not partition motor/
passive/contact work or prove which feedback component causes the final error.
Other intervals supply strong opposing contact force. Across the whole1.3s,
contact/gravity integrals along the changing downhill direction are−3.180 and
+3.635Ns; these are not fixed-world momentum components. Belt actuation is
prescribed surface speed, so speed saturation does not establish a finite belt
motor torque envelope or static holding insufficiency.

**Observer/timing/ref/preview:** Full260-interval force discrepancy RMS.02010N;
same-filter physical-vs-observer intrinsic direction RMS.08265°, max.40917°,
seeded once from native filtered wrench100.5s. Final controller normal can
differ6.406° from current interval pressure normal; desired-up rate later peaks
184.945°/s while native angular-rate reference stays zero. At100.900s normal
gap is only.0106° and own up-error4.337°, so the later normal event is not
silently assigned as the earlier pulse cause.

Within181 interval-END focus rows, family differences are52 versuslast-solve
pressure,56 versusprior5msmean;16 last-solve differences agree with interval
mean,9 inferredfamilies have no pressure on any of its five samples. These
are timing/representation comparisons, not clean observer-error counts. All724
selected-horizon associations cover future samples, maxceil-rounding.857ms.
For100 prepared targets, CV-vs-actualfuturepose margin disagreement on the same
frozen plane is.175mm RMS/.533mm maxabsolute. Geometric exposure is not load
onset, so43 future-loaded targets are not a43%-accuracy score.

**Explicit posthoc supplement:** A new separately bound pulse ledger decomposes
held command, contact family force and LQR blocks, without changing original
definitions/gates. Across181 command-START focus holds,148 beltAnonzero commands
include38 no-contact/67 partial/43 all-five pressure;103 clippedholds include
7 no-contact/59 partial/37 all-five. Both181-row scopes differ by one shifted
interval and are labeled. Unloaded shell reaction torque is not called
ineffective. The full world impulse residual is approximately
[.000079,.000194,.000041]Ns.

**Independent validation / setup history:** COMforceclosure over260 intervals
RMS.01971N/max.17146N against18.2466Nmodelweight. Private MuJoCo kinematics,
without dynamic integration, independently reproduce COM and all724 original
preview margins/gaps/residual velocities;26,264 scalar leaves agree, COMforce
maxdifference1.45e−12N and anglemax1.41e−10°. Sixteen random-state kinematic
checks pass. Nine analysiscontracts includeearlier8; sixrunnercontracts and
threearchivecontracts are separate scopes, not a full repository suite or
additional physical trials. Retain analysis-orchestrator and posthoc-pulse
missing-space compile drafts and corrections, in addition to the prephysics
failures above. Sources are separately sealed before new-array reads; frozen
runtime/core/definitions and previous reports never change.

**Decision:** Keep LQR/observer/feedforward selected. The strongest next causal
target is loaded-belt feedback during transfer, with balance/tracking/release
effects assessed separately. Such an isolated same-prefix intervention is
proposed, not run or promoted. No new force controller or estimator is built.
The unchanged trace identifies physical timing and command sources, not a cure.

**Evidence / preservation:** [I-81 report, PDF, plots, summaries and reproduction](docs/iterations/2026-11-28/slope-response-trace/README.md).
Compact evidence binds83 files plus its manifest,7.29MB, with389 exact
source/structured-diagnostic archive members independently stream-hash checked.
Full local raw archive93,890,599bytes/586 verified regular members has SHA256
`361e762fa174ff7df312b40f41798487213dd471774f416efbd4a8a9240784a7`.
It includes recorded NPZs/full previews, original registered prerequisites,
final proofs/summary, failed stages and exact source. Explicit omission inventory
has424 paths. Dated presentation notes, teammate handoff and standalone ChatGPT
context are updated; large raw arrays remain local in the identified bundle.

I-81 final repository QA checks383 authored local links, all83 compact file
hashes and389 source/diagnostic archive members, independently hashes the full
raw bundle, and rechecks all94 source/59 input bindings. Production-source diff
is empty. These are evidence/documentation checks, not further physics or
repository-suite results.

## I-82 / 2026-11-28 / completed and analyzed: current-event belt capacity comparison

**Question / authorization:** User requests the matched0.30-versus0.60m/s
comparison on the current figure-eight and explicitly requests video. Earlier
I-49 tested a different44s/+0.90rad/yaw45 route with mixed results; its capacity
arms were not adopted. I-81 deliberately replayed the0.30 baseline. Do not
mistake the old sweep for evidence on this current133s/−1rad/yaw158 episode.
Start revision `907e55a4c984fea485f3ed20bc4f67e5e358cf7f`.

**Planned change:** Two fresh full133s original I-76 native N Gazebo/DART
eight−1 runs, both belt operating caps0.30 (B030) or0.60m/s (B060). Same
rough-stress Mars path, initial state, phase, yaw, fixed0.30-design config/gain
bank/ordinaryK, momentum observer, support locator, rolling inverse, feedforward,
preparation and motor torque bounds[1.5,.6,.6]Nm. Override physical and measured-
state mirror operating bounds after design construction. Incoming preparation
uses the operating cap too; this is a capacity-interface comparison, not an
isolated final-clamp change. No heading helper, retiming, new force controller
or production/default edit.

**Integrity / recording:** Run B030 first and require all79 original I-76
precision fields and26,601 rows to match exactly through133s before B060.
Separately retain first changed diagnostics/request/applied input and physical
state in B060; bounds differ fromreset and preparation can change requests
before any applied difference. Do not demand false all-field identity through
the first changed applied command. One native observer/preview per control row,
original truth guards and old source/input/plugin/gain hashes remain required.
Reuse the unchanged1ms contact recorder over100.5–101.8s; no extra feedback,
mirror step or truth-to-control input. Candidate physical early failure is a
reported result, preserved without retuning/retry; process return and full
physical completion remain separate.

**Predeclared comparison:** Whole moving[3,123)s timed/geometric errors and
full[0,133]s transients, final2s position/speed/rotation/attitude settling, plus
fixed100.5–103s event window. Report actual/desired motion, tilt, own attitude
target, rotation, acceleration, motor limits and both own-cap and original0.30
clipping seconds/fractions/excess. A larger denominator alone is not improvement.
Register numerical benefit/nonregression margins before outputs; report partial
benefits even if the aggregate screen fails. One phase cannot adopt a default
or establish a loaded motor rating.

**Video:** Full133s side-by-side at1× physical elapsed time, both native N with
explicit0.30/0.60 labels, same world-up camera/reference/path/trail, full10s goal
hold. Also show98–104s event clip if feasible. Recorded Gazebo/DART poses with
MuJoCo visuals only; no physics/controller replay for rendering. Ended physical
runs are visibly frozen and labeled rather than presenting later simulated
motion. Sources/inputs are sealed before rendering.

**Status at proposal (retained):** Implementing scoped harness/metric/media contracts and
source registration only. No I-82 physics, outcome, improvement or adoption at
this entry. Local evidence root: `results/current_belt_capacity_20261128/`.

**I-82 prephysics registration / launch:** Eight focused runner contracts pass;
an earlier system-python127 compile setup is preserved and corrected using the
explicit virtual-environment interpreter. Seven pure metric contracts pass.
Independent harness review confirms original controller/design, both operating
bounds, truth guards, once-preview ordering and read-only substeps. Four initial
presentation contracts pass; counts are separate scopes, not full-repository
tests or physical trials.

Protocol SHA256
`ce39ad0f0cd6c3748e764b72d413b45ad20353c1deb641bdbd722c35402dc400`
binds93 sources/59 inputs. Numerical comparison definitions/core are frozen
before outcomes. Gazebo-environment preflight passes. One serial launcher starts
B030 at08:17:09UTC and gates B060 on full original baseline parity. Actual
process exits and physical-horizon/failure outcomes will be reported separately.
No I-82 outcome is claimed at launch; all prior sources/records remain unchanged.

**Analysis/media structural corrections before array reads:** The scorer's pure
geometric helper from original I-76 was omitted from the physics-source maps;
it is an analysis-only dependency. Preserve the frozen protocol and stage01
scorer, register the helper's exact bytes at08:18:10UTC before either case has
saved precision or outcome arrays, and use separately named stage02 wrapper
accepting that one supplemental binding. Numerical core/definitions/gates do
not change. Separately, inherited video decoding assumed1600×960 while the
new canvas is1600×1010; preserve original renderer and use a new dimension-aware
stage02 renderer before any array read/render. Five final presentation contracts
include the earlier four, not nine. Neither correction changes physics or
requires a simulator rerun.

**Numerical correction before I-82 scoring array reads:** An old-I-76-only parity audit
exposes signed-max world-z spin where the registered physical peak requires
absolute-max. Preserve frozen `core.py`; a named stage02 core changes that one
line and adds a negative-rate contract. Registration08:23:21UTC is after B030
precision exists, before B060 precision exists, and before any I-82 scoring
array is read. Definitions, margins, frozen physics source and gains do not change.
Retain earlier parity/setup failures and Path-metadata error; corrected old
parity is14/14exact. Final eight pure metric contracts include earlier seven.
The canonical scorer is `evaluate_stage03.py`; there is no physics retry.

**Completed physical outcomes:** Both actual processes return zero and both
physical episodes reach133s,26,601rows, with no physical failure. Fresh B030
matches all79 original I-76 precision arrays byte-for-byte across the entire
episode before B060 launches. Both physical1ms captures have1,300samples over
260held command intervals. The closed-output seal binds456files. B060 first
changes applied input and nonbounds diagnostics at80.880s; physical/observer/
truth arrays match inclusively through that boundary. Later pulse differences
therefore compare different histories, not a same-state local intervention.

**Predeclared result:** PASS_CAPACITY_SCREEN;111/111setup and30/30performance
checks pass. B030→B060 moving timed RMS46.359→23.362mm, full timed peak
336.408→72.167mm, moving geometric RMS39.871→15.205mm, final goal
32.880→0.877mm. Own-target up-error peak9.461→2.880°, absolute tilt peak
12.230→11.871°, XY speed peak.672→.257m/s. One independent raw reduction
agrees with124scalars and all30gate values/limits/names/decisions, maximum
difference1.74e−12. This is a substantial positive capacity effect in this case.

**Settling limitation:** Neither passes the strict four-condition final hold.
B030 fails position and rotation. B060 passes position, translation speed and
own-target up error, but final2s maxrotation.106371rad/s≈6.095°/s exceeds
.05rad/s. Its maxgoal distance.970mm and maxXYspeed.290mm/s demonstrate close
return and near-stationary translation without establishing full settling.
Screen acceptance, physical completion and complete settling are separate.

**Supplemental force evidence:** A post-primary, separately registered
descriptive reduction records different capacity histories in100.5–101.8s.
At100.900s B030 ground10.598N+gravity3.234N gives13.833N downhill; B060
ground−3.278N+gravity3.265N gives−.0123N. B060 avoids that large pulse at the
same clock, after histories diverge80.88s. No force gate, same-state causal
claim, motor-work decomposition or single-command cure follows.

**Media and preservation:** Full133s1× side-by-side and98–104s excerpt render
saved Gazebo/DART poses only, with one camera and no control/physics replay.
All1,331full and61eventframes decode; encoded frames/geometry are inspected.
The33-member visualZIP is7,897,618bytes, CRC+SHA checked; SHA256
`18b79c3893ff9022c2b30a793d06326bcaf34c995f220674485cf9d7b076302e`.
[Report, PDF, videos, exact evidence and reproduction](docs/iterations/2026-11-28/current-belt-capacity/README.md).
Packaging closes four supplemental registered analysis/media dependencies
outside93/59physical bindings at original paths; preserve old and corrected
helpers/contracts. Compact source/data metadata and a separately verified full
raw bundle retain both successes and setup failures. Scoped checks are not a
full repository suite and are not summed across overlapping contract stages.
The first raw archive attempt stops before tar construction on relative/absolute
CLI-path formatting; preserve `full_evidence_stage01/archive_failure.json`.
Separately named stage03 helper resolves those paths and writes a fresh stage02
archive. Six final pure packaging contracts include the earlier five/four; no
physics, analysis result or movie changes for this packaging correction.
Final local raw archive181,641,179bytes/971stream-verified regular members has
SHA256 `dcb4a7951b13db65c9779f7c58209d5f48a000c9a5c1b77287f29460da5df092`.
It includes965projectfiles and6metadata members;1,195explicit omissions are
inventoried. Compact evidence binds152files/9,304,438bytes plus its manifest;
its exact source/structured-diagnostic tar has665verified members. All original
93sources/59inputs/456sealedoutputs remain unchanged through final packaging.

**Decision:** Keep original LQR/observer/contact-feedforward architecture.
Retain0.60m/s as the leading experimental capacity variant for this episode;
preserve0.30as benchmark and leave production defaults unchanged pending broader
phase/route validation. Retain I-49's different-case mixed result. Ideal surface-
speed capacity is not a demonstrated motor envelope. Residual spin remains
unresolved; no new estimator or force controller is warranted by this comparison.

**Final repository QA:**399authored local links resolve;152compact file hashes
match their originals,665compact archive members verify, and the full raw
archive hash is independently rechecked. All33visualZIP members pass CRC/SHA.
All93source/59input/456closed-output bindings still match. Staged whitespace
checks pass and production-source diff is empty. These are preservation and
documentation checks, not extra physical runs or a full repository test suite.

**User objective clarification / proposed follow-up, 2026-11-28:** Terrain
disturbance and temporary path departure are acceptable; evaluate how quickly
tracking and balance recover, alongside anticipation from previously observed
terrain. I-82's lower whole-route errors do not by themselves establish shorter
event recovery time. Proposed metrics should separately report peak departure,
return to the intended path section with controlled velocity/balance for a
continuous dwell, secondary departures, command saturation and residual spin.
Exact event anchors/bands/dwell and comparisons are not yet registered or run.
Keep capacity fixed within each comparison so anticipation is not confounded
with the I-82 bound change. Retain LQR and the momentum observer; a stored map
would supply uncertain terrain geometry for preview/reference/feedforward,
while actual wrench/load inference remains necessary. I-44/I-45 were offline
geometry/contact-forecast diagnostics, not live map-assisted recovery trials;
their coverage/forecast limitations do not reject terrain sensing generally.
First quantify recovery in existing records and define one controlled slope
event before proposing another map-assisted actuation experiment. No new
physics, controller, camera integration or recovery result is claimed here.

## I-83 / 2026-11-28 / completed and analyzed: recovery after the terrain episode

**Question / authorization:** The user accepts temporary terrain disturbances
and asks to prioritize how quickly tracking and balance recover, with terrain
anticipation as a complementary route. User approves measuring existing runs
then testing one bounded terrain-informed adjustment if the available geometry
can support it. I-83 evaluates the two existing I-82 Gazebo/DART recordings;
it launches no new physics and does not change their original gates.

**Comparison / definitions before new reductions:** Outcomes of I-82 are already
known; this is a posthoc new-metric assessment, not blind preregistration. Fix
the historical100.5s contact-window anchor, search departures through104s and
follow both full recordings through133s. Restrict path projection to original
figure-eight u[.75,1] on the4097vertex full polyline to avoid accepting another
lobe at the crossing. Report timed and intended-section recovery separately.
Primary bands20mm position/path,20mm/s velocity residual,2°own-target up error,
15°common absolute-tilt guard;2scontinuous dwell,1ssensitivity and.1squalifying
exits. These are stated engineering preferences, not stability limits.
Spatial recovery uses the nominal velocity at projected path progress, avoiding
a timed-position deadline; timed position/velocity is separately evaluated.
Spin .05rad/s is an additional separately reported full-motion condition.

**Censoring / interpretation:** Already outside at100.5 has unknown earlier
onset; report elapsed return from the anchor, not physical disturbance latency.
No qualifying departure is distinct from zero-latency recovery. A run lacking
the complete dwell is right-censored. Report later exits and sustained-through-
end status; changing terrain can produce new disturbances, so do not label
every later exit as overshoot from the original event. Freeze definitions and
exact reduction/verifier sources before reading the new arrays. Keep original
I-82source/input/output bindings, raw data and earlier outcomes unchanged.

**Status at implementation (retained):** Pure analysis/contracts and independent verification are being
implemented under `results/recovery_assessment_20261128/`. No I-83 recovery
result is claimed yet. The terrain-informed control arm is a separate proposed
experiment: same0.60capacity in both arms, current observer/load feedback kept,
future terrain supplied only to preview/preparation with causal-map confidence
and exact native fallback. No new camera/control trial is claimed here.

**Pre-reduction registration / development:** Root protocol SHA256
`85f16fd35cbadd3ead3741b9d76f539df26cc7b58f8b3e882ff9de12a094e25c`
binds9sources/17inputs and rechecks all original93source/59input/456closed
output bindings before new reductions. Fifteen final pure metric contracts
include the earlier13;14independent synthetic contracts are a separate scope.
Preserve draft failures: accumulated floating clocks made a401state two-second
dwell appear short; validated integer interval counts correct it. A same-
quaternion zero-angle fixture had an overstrict arccos roundoff tolerance;
correct the fixture tolerance before scoring. Also correct focus command
integration to half-open[100.5,104),3.500heldseconds, while state endpoints
remain inclusive. These are pre-reduction fixes, not outcome tuning. Exact
sources, tests and failed stages are retained; no physics is rerun.

**Completed result:** Canonical reduction returns actualexit0. All five criteria
are outside at100.5s, so onset is left-censored. B030→B060 first path-motion
entry109.960→103.880s (elapsed9.460→3.380s). One-second-dwell entry
116.955→103.880s, but primary two-second entry116.955→117.675s: B060 is
.720s later on that measure. Its first good interval103.880–105.585s lasts
1.705s; velocity residual interrupts it105.590–106.000 while geometry and
attitude still pass. Geometry later exits108.045. Do not claim all recovery
metrics improve or classify every later exit as the same disturbance.

B060 path-motion remains good117.675–133s; B030 has two qualifying later exits,
first126.555, and ends outside. Geometric2sdwell entry114.925→103.880s;
timed-motion2sentry116.955→117.615s. Neither strict path-full nor timed-full
criterion has any acceptable postanchor state because rotation persists; both
are right-censored. Postanchor20mm-path-excess integral.906236→.190451m·s;
focus peak intended-section departure316.714→37.526mm. Report severity,
first return, sustained return and residual spin separately.

**Independent verification / decision:** Raw reconstruction checks60signal
arrays and10predicate arrays sample-exact over26,601states per arm;1,317
numerical ledger leaves and every nested schema/status/censor/count/null match.
Verification uses no canonical metric imports. These are overlapping reduction
checks, not extra physical trials or a full repository suite. Keep original
LQR/observer architecture and I-82's positive capacity finding; do not replace
the registered2sdwell with a more favorable1sresult. Proceed to the separately
registered observed-map action audit before any live anticipatory trial.
[I-83 plots, PDF, ledgers and reproduction](docs/iterations/2026-11-28/recovery-assessment/README.md).

## I-84 / 2026-11-28 / completed audit, stopped before live trial: observed future terrain for preparation

**Question / authorization:** Following the user's approval, investigate one
bounded anticipatory action while retaining LQR and the momentum observer.
Use the same0.60m/s operating bounds in both arms so the effect of terrain
knowledge is separated from I-82's capacity effect. I-83 first quantifies
recovery in existing recordings. No live I-84 result is claimed at proposal.

**Candidate / information boundary:** Keep the current observer-derived plane,
loaded contact records, holding feedback, gains and current tangent velocities.
Only different private future poses in the existing120ms incoming-drive preview
may query previously delivered four-camera terrain memory. Require supported
centre and foot fits with3mm consistency; otherwise exact native fallback.
Reuse original activation/blend/load/command bounds. The map supplies geometry,
not known future loads, friction, forces or future executed configuration.
Four views retain original20Hz capture,50ms delivery, exact simulated capture-
time pose and observed-only memory settings. No SLAM or production changes.

**Registered audit before live decision:** Implement pure/static contracts,
freeze exact source/settings/dependencies then traverse saved B060 causally.
Audit0.5suniform anchors plus all5ms99.5–104s anchors; primary action window
100.5–101.8s. First require native preview reproduction within1e−9 and causal
current-load/current-velocity preservation. Require at least10 primary-window
anchors with an accepted mapped future support on a nonzero preparation blend
and a normalized applied-command change at least.001 using the unchanged
actual bounds. No post-outcome threshold tuning. Unsupported/unknown anchors
remain in denominators. If no concrete opportunity is shown, stop at the audit
and record the limitation rather than launch a zero-action live comparison.

**Status at proposal / evidence (retained):** Source interfaces audited; isolated runtime/contracts
are authorized, raw-value reads and physics await source registration.
[I-84 proposal and subsequent evidence](docs/iterations/2026-11-28/terrain-recovery-preview/README.md).
Old I-44/I-45 records remain unchanged. A camera-assisted actuation improvement
has not yet been demonstrated by those offline tests or this proposal.

**Frozen implementation / completed audit:** Registration SHA256
`bb8712febb1e5a57b0f274806c88482fa7a253d2d69b977d254ba7379f6d404b`
binds100sources/191inputs, including explicit mirror/optical XML asset closure
and exact CAD/terrain sources. Original I-82 93/59/456 bindings remain unchanged.
Optical scene/crop is sealed before array reads; crop is certified against
analytic route/domain bounds, not executed future positions. Eight static
contracts pass. User-authorized shadow audit returns actualexit0, traverses
26,601saved rows, and evaluates1,158unique anchors (267uniform+901dense−10
overlap). No new physics, controller command or observer update occurs.

**Registered result / why:** Native preparation reconstruction and current
load/velocity/margin preservation each have maximum error0. Focus has0/261
qualifying command opportunities, below fixed10; decision
STOP_NO_REGISTERED_FOCUS_UTILITY_NO_LIVE_TRIAL. Separately registered posthoc
decomposition shows accepted centre/foot future fits at261/261focus and901/901
dense anchors (4,176/4,176 and14,416/14,416unique patch/pose queries), but BOTH
native and mapped preparation weights are zero at every dense anchor. Actual
shadow command differences are exactly0 throughout99.5–104, including lead-in.
This is inactivity of the selected unloaded-preparation interface, not missing
camera visibility at this event or a general rejection of mapped terrain.

Elsewhere267uniformanchors include94accepted/nonzero-blend proposals,50above
the same.001command threshold;44have no accepted selected support, and222/267
have every future query accepted. Do not
select a new live event after seeing those results. Unknowns and716rejected
uniform queries remain counted. Captured2,661four-view batches/10,644frames,
delivered2,660with1pending at133s, preserve actual sensor time causality.
Full raw depth/calibration/pose/time file205,318,137bytes and rows46,433,954bytes
remain local, with exact source/asset bindings and per-file hashes.

**Review/setup qualification:** Exact raw-pose current/future classification
has a potential zero-lookahead quaternion-normalization edge. Explicit current
guards are0across this dataset; do not generalize them to a deployment proof.
Preserve a post-analysis metadata hash helper failure (unavailable file_digest)
and its streamed-SHA correction; no audit result/threshold changes. Static
contracts, reduction checks and capture batches are different scopes, not
additional physical trials or a full-repository suite.

**Decision:** Honor the registered stop; no zero-action live trial or claimed
camera-driven recovery improvement. Keep native LQR/observer/feedforward and
the0.60capacity candidate. Future terrain shaping of loaded-motion reference
(lean/rate or approach braking) is a separate proposed hypothesis, not an
implemented result. Preserve the useful map coverage and the negative action
finding together with I-83's dwell-dependent recovery nuance.

**Independent audit / media:** Every1,158anchor's native blocksum/blend/fade/
clip, current guards and shadow input is independently reconstructed. Maximum
native residual1.74e−18, shadow-command residual6.94e−18, currentguard0;
all capture poses/calibration/validity/ranges/timing pass (posemax1.78e−15).
Six pure independent contracts are a separate scope. Full dense-window
accepted geometry versus zero eligible blend is confirmed, including lead-in.
Two-pagePDF/timeline/causal-depth figure use saved observations and label shadow
status. Preserve stage01 layout and clearer stage02; no science is rerun.
I-83's new326frame recovery-annotation video uses original I-82 frames only,
all decoded, with three separate pure media contracts. Portable14memberZIP
is4,590,393bytes withCRC/SHAverified members; SHA256
`a6e534b57e55e6392706727bab870a6ca9c91f4abe17f0fd58b123c9da4d109a`.
It includes both new PDFs, the recovery video, audits and context revision19.

**Final preservation:** Combined local raw bundle383,343,894bytes has SHA256
`481f4d49a4ca54a005a97250a78d40dc1e8327106f971b2e9f9a1a5463bd3753`.
All662project members are stream-hashed/size-checked and4metadata members
byte-verified (666regular members total), restoring314registered original-path
prerequisites. It includes all camera depths, complete query rows, new signal
arrays and videos;19cache/curation omissions are inventoried. I-83compact
evidence binds51files/2,303,242bytes plus manifest with92source-archive members;
I-84binds49files/5,309,997bytes plus manifest with158source-archive members.
Original I-82 93/59/456 bindings and I-83 9/17 plus I-84 100/191 bindings are
rechecked unchanged. Living presentation/handoff/context notes are updated
separately; no production controller/estimator or defaults change.
Final repository QA verifies422authored local links, all100compact file hashes
and both manifest bytes, all92/158compact source-archive members, the full raw
bundle hash and all14visualZIP members byCRC/SHA. Staged evidence bytes are
checked against both manifests; whitespace passes and production-source diff
is empty. These preservation checks add no physics or repository-suite claim.

## I-85 / 2026-11-28 / completed and rejected: one bounded terrain-informed lean trial

**Question / authorization / stop rule:** The user authorizes one loaded-motion
terrain-informed attempt, explicitly asking to abandon the direction if not
useful and focus on baseline motion recovery. One fixed candidate, one fresh
native/candidate pair, no parameter search or outcome-dependent retries. Setup
errors may be corrected in preserved named stages; physical regression is an
outcome, not a reason to retune and replace the original result.

**Change / conditions:** Original133s Gazebo/DART native I-76 eight−1/yaw158
rough-stress route and original LQR gains/configuration remain. Both arms use
0.60m/s operating belts after original0.30-based gain construction. Current
observer contact/normal/load, holding support torque, gain selection, rolling
allocation, synchronization, timed XY reference and torque bounds remain
native. Both capture four ideal depth views20Hz,50msdelivery with exact
simulated capture-time pose. No SLAM, new estimator, heading or path retiming.

At99.5–104s only, candidate future-minus-current mapped normal contrast at
current inferred foot / measured-CV0.50sahead supplies extra lean. Cap raw
correction2°, smooth only correction withtau0.10s and≤1ms SSP-Heun steps.
Quintic1sramps99.5–100.5 and103–104 have derivative≤1.875/s; allocate inner
state rate.15−radians(2)*1.875≈.0845502rad/s so added tilt-chart/rate remains
≤.15rad/s including ramps. Use SO(3) left Jacobian/equilibrium/actual-body
frames for the additional angular-rate component; native zero-rate convention
for its own changing target/yaw remains. Unknown map targets0; window output
is exactly native outside its bounds. A declared combined-tilt safety guard
cannot silently project/retune the candidate. Static contracts precede physics.

**Comparison / declared acceptance:** Fresh native N must match all79 I-82
B060 fields/26,601rows exactly before T. Require physical/observer prefix
identity through first changed applied command. I-83 primary path-motion
recovery uses the SAME unmodified native target RULE at each arm's current
observer state; candidate changed-target error and same-clock N target error
are separately reported. Require2sdwell entry≥1searlier than freshN, an
uninterrupted acceptable tail through133s, non-null applied change and fixed
full-route/focus tracking, balance, velocity, spin, acceleration, command-step
and clipping nonregression margins. Compare1sdwell/firstreturn separately;
do not replace the primary2sresult with a favorable secondary metric.

**Status / evidence:** Isolated runtime, live harness and evaluator are being
implemented under `results/terrain_lean_trial_20261128/`; no I-85 physical
outcome exists yet. [Proposal and final evidence when complete](docs/iterations/2026-11-28/terrain-lean-trial/README.md).
I-82/I-83/I-84 raw data, source, accepted/negative findings and defaults remain
unchanged. A failed/null candidate will be parked rather than expanded.

**Prephysics registration / launch:** Protocol SHA256
`20da805827396858da0dc1c60d51b12e045bca0e3a137065319262fef1e82667`
binds117sources/218inputs and rechecks original I-82 93/59/456 bindings plus
the exact prior optical scene/asset closure. Thirteen unique policy contracts
and seven unique runner contracts pass in BOTH local and actual Gazebo Python
environments; repetitions are not26/14tests. Four prospective scorer contracts
include earlierthree, and three presentation contracts are a separate scope.
Actual physics environment probe:Python3.12.16,NumPy1.26.4,MuJoCo3.16.0.
Preflight passes. Serial launcher records source/arguments and actual exits;
N begins09:48:33UTC, with T blocked on full exact N baseline parity. No I-85
performance outcome is claimed at launch.

**Prephysics refinements retained:** Use byte comparison for all79fields,
including signed zero and NaN payload, with a negative-zero fixture; value
equality alone would not establish the declared bit identity. Scorer initially
passed all79arrays into a finite-measurement assessment; some solver-truth
fields legitimately contain unloaded NaN. Preserve that draft and restore
the I-83 measured/reference/command11-field boundary with a new regression
contract, without changing numerical gates. A draft same-clock-N attitude
reference is preserved; before new outputs, use the common unmodified native
RULE at each arm's actual observer state so different terrain positions are
not automatically penalized and changed-target tracking cannot alone pass.
These are prephysics implementation/definition clarifications, not tuning
after candidate outcomes. Controller/estimator production sources remain exact.

**Closed native replay / analysis-only semantic correction:** Fresh N completes
133s with all79fields byte-exact I-82B060, observed process exit0; T starts
09:56:14UTC. Independent review then detects a scorer bug before any new I-85
array reduction or T precision/outcome exists: a final2sgoodtail was being
called uninterrupted recovery after the FIRST2sentry. Preserve original frozen
scorer/definitions and all117physics-source hashes. Separately registered
`evaluate_stage02.py`/`definitions_stage02.json` implement the declared intent:
the first2sentry must start the uninterrupted good tail through133s, with no
later bad state. Five prospective contracts include earlierfour plus an
early-good/bad/final-good counterexample; independent four contracts include
the corresponding single-bad-state check. Register exact correction source
and timing before new array reads; numerical bands,1simprovement threshold,
controller policy and physics are unchanged. Keep the legacy-tail-only
decision alongside the corrected decision for transparency. No rerun/tuning.

**Separately registered old-baseline recovery diagnostic:** While the pair
runs, inspect only original I-82B060105.4–106.1s around the known I-83velocity
interruption. Source/input/window registered before reopening that old array;
no new I-85 outputs or acceptance changes. At105.525s last1ms pressure is0
while filtered inferred load is16.57N; pressure returns17.85N at105.530 and
later reaches36.07N at105.725. The largest5ms actual-velocity and new-command
changes both occur105.530; the new command acts AFTER the recorded state.
This is not proof of a complete5ms airborne interval, nor does it exclude
effects of the preceding held command or establish interval-force causality.

Velocity residual crosses20mm/s at105.590 and peaks107.139mm/s while intended
path error≤8.237mm, native up error≤1.258° and absolute tilt≤9.303°. All
commands remain unsaturated, belt commands/preparation/heading/fade/clipping
deltas are0, and inferred shellA identity has no transition (140/141saved
last-step pressure labels agree). Rolling joint references remain small rather
than spiking. Current normal-derived target relaxes from~9.3°to~5.6° while
angular-rate reference is0. This narrows a baseline follow-up toward the
contact/normal/reference transient and velocity-recovery response; it proves
no complete cause or controller cure. Exact JSON,141row signals and checked
plot remain under `analysis/baseline_recovery/` with timing qualifications.

**I-85 completed physical comparison / decision:** N/T both reach133s,
26,601rows with no physical failure and observed exits0. Fresh N all79fields
match I-82B060 byte-for-byte. T's first applied difference is99.505s; inactive
prefix/state/observer history checks pass. Canonical and independent decision
STOP_CANDIDATE,36/37checks pass; only primary recovery benefit fails. Two-
second uninterrupted recovery entry117.675→118.325s,0.650s LATER versus the
required≥1s earlier (T≤116.675). Both then stay goodthrough133s. Legacy-tail-
only decision alsoSTOP; semantic correction does not change acceptance here.

Retain partial benefits: movingtimedRMS23.362→21.809mm, fulltimedpeak
72.167→65.163mm, focusvelocityresidualpeak33.177→23.498mm/s. Focuspathpeak
37.526→38.799mm andfinalgoal.877→.986mm worsen slightly; all nonregression
checks pass. Fulltilt/speed/spin peaks are unchanged; actual-bound clipping0
both. This does not meet the user's sustained-recovery objective. Honor the
stopping instruction: park terrain assistance, no parameter tuning/newruns,
keep native LQR/momentumobserver/feedforward and focus baseline recovery.

Actual added lean peaks.479684°; added rate.04968rad/s; mapaccepted900/901
active-gridrows(oneclockboundaryrow); outputs exactlyzero outsidewindow and
actualfeedbackangularreference matches. MaxnormalizedN/Tinputdifference.1805
includes closed-loop history effects. Bothcapture2,661batches/deliver2,660/
pending1. Independent checks match60signalarrays,10sample-exact predicates,
1,568numerical leaves andall gates. These overlapprimarychecks, not extra
trials. SupplementalinterventionauditNumPy-boolJSON failure is preserved and
fixed in newstage02; no numerical/controller change. All117/218/700bindings
remain unchanged. New336frame eventmovie decodes; encodedframes/geometry
inspected. PortableZIP12members/2,049,259bytes CRC+SHAverified,
SHA256 `e3a60521c9c8abc712f5af1a83ae18bf3e80734a89aae27a44679c0e12e41718`.
[I-85 complete record, video, PDF and baseline follow-up](docs/iterations/2026-11-28/terrain-lean-trial/README.md).

**I-85 preservation:** Full local archive757,684,389bytes SHA256
`950d57363ad251d904d9a2ae5c6b312f08dde40b6aa7b7f691036b8875cf9612`
contains2,381stream-hashed/size-checked project members and4exact metadata
members(2,385regular total),335original-path prerequisites and24explicit
cache/curation omissions. All camera depths, policy records, raw physical
arrays, models, exact sources, failed analysis stages and media are retained.
Compact snapshot binds148files/6,583,460bytes plus manifest; its exactsource/
metadata archive has902verified members. Handoff/contextrevision20 and dated
presentation notes retain the failedobjective and partial benefits. No default
or production-controller/estimator change; terrain assistance is parked.
Final QA checks412authored local links, all148compact hashes plus manifest,
902source-archive members, the independently rehashed full raw bundle and all
12visualZIP members byCRC/SHA. All117source/218input/700closed-output hashes
still match; production-source diff is empty. Authored/all other staged
whitespace passes; the exact preserved partial intervention-stage01JSON ends
after a key/space at the serialization failure and is deliberately exempted
from whitespace cleanup to retain its original hash. Correct stage02 is valid.
Staged compact blobs are verified against the manifest. These checks add no
physical trial or full-repository-suite claim.

**2026-11-28 scope follow-up / decision, not a new experiment:** The user
confirms baseline motion recovery as the priority after the small I-85
difference. Terrain assistance remains parked. Multi-contact work is deferred
until its relevance is demonstrated; it is not assumed to explain the
105.53 s velocity excursion. Existing I-04 fixtures already demonstrate two
loaded rims and two loaded points on one shell. Multiple loaded contacts do
not necessarily immobilize a sphere: a ball can roll along a symmetric
V-groove while both faces support it. This is a kinematic example, not a
completed moving-groove experiment. A nearly unloaded contact can often be
neglected in the present force balance, but an impending load transfer can
still matter. Solver manifold-point count alone is not a count of independent
supports; assess separated patches, force/impulse shares and their effects on
moments and rolling constraints before adding a multi-contact estimator.

**Proposed baseline diagnostic, not implemented or run:** Reproduce the
105.4–106.1 s event with the unchanged I-82 B060 native LQR, momentum observer,
inferred-contact feedforward and 0.60 m/s operating limits. Record 1 ms
interval contact forces and the commands held over each interval; distinguish
the initial physical disturbance from the later velocity-recovery response.
Then use matched interventions to test the current normal, holding and lean
reference response if the trace supports them. Do not label a same-row new
command as the cause of its preceding state change. Keep existing recovery
bands and assess return, persistence, balance and residual spin separately.
Whole-target smoothing is not an untested cure: I-43 already had mixed local
benefits and failed broader gates. No new simulation, control change, test
count or causal conclusion is added by this follow-up.

## I-86 / 2026-11-28 / completed diagnostic, baseline retained: recovery interval-force trace

**Question:** What initiates the known 105.53 s velocity excursion, how does
the native controller subsequently recover, and do multiple loaded supports
materially participate? The I-85 posthoc 5 ms record narrows the question but
does not provide interval forces or establish a causal control fix.

**Authorized work and fixed conditions:** One fresh unchanged I-82 B060 native
prefix through 106.5 s, original I-76 rough-stress Mars figure-eight, shaft
start -1 rad, yaw 158 degrees and original 133 s reference program. Preserve
the original 0.30-based LQR design/gain bank, momentum observer, current support
inference, feedforward and preparation; use the same 0.60 m/s physical/mirror
operating belt limits as B060, motor bounds [1.5, 0.6, 0.6] N m. No terrain
assistance, heading helper, retiming, new estimator or production change.

**Implementation and comparison proposed:** Capture native states, admitted
contact positions/normals/forces and actual held commands every 1 ms through
105.0–106.3 s, retaining 5 ms feedback. Require all 79 original B060 precision
fields to reproduce the 21,301-row prefix byte-for-byte, except the explicit
final unheld-command flag. Reconstruct whole-robot COM momentum offline and
compare contact plus gravity over completed intervals. Force-times-step sums
are sampled impulse estimates, not exact exported solver impulses. Evaluate
the fixed 105.4–106.1 s recovery window and distinguish the command that acted
before a state change from the new command emitted afterward.

**Planned evidence and decision:** Preserve raw contact and command ledgers,
independent force/kinematic checks, descriptive support-load/impulse shares and
plots. Multiple solver points alone are not independent loaded supports.
Inspect separated contact groups with fixed descriptive load sensitivities,
without fitting thresholds or introducing them into control. This shortened
diagnostic is not a full-route acceptance test. A targeted intervention is
conditional on the resulting evidence; no cure or completed run is claimed
at proposal. Exact result-owned sources and preread definitions will be bound
before their respective physics/data use under
`results/baseline_recovery_trace_20261128/`.

**Implemented, registered and run:** Physics registration binds 99 sources and
66 inputs, SHA256 `e2255a7ef6bda5271cfb56fb34d26b3076c9e20239e5bfe5aecddf2db3dcf85f`.
Observed process exit zero; all 79 baseline precision fields match over 21,301
rows. Capture contains 1,300 substeps, 260 holds and 261 read-only snapshots,
with one original command/observer/preview per 5 ms. Closed seal binds 646 files,
SHA256 `399521947dfabf300ccfa549b85a5fa773db7ca4e0c4ab863306c53397818c0d`.
Analysis and independent verifier source/rules were separately registered before
new array reads. Six unique runner contracts pass in two environments; repeated
invocations are not added. Four primary, six independent and three rendering
contracts have separate scopes; no full-repository-suite claim.

**Observed outcome:** All positive normal pressure over 105.0–106.3 s belongs
to shell A; loaded solver points span at most 1.2245 mm. There is no second
loaded family or 10 mm spatial group under the fixed 1/5/10% descriptive share
checks. Two 1 ms solves, ending 105.525 and 105.724 s, have no resolved contacts
or ground force; at the first gravity accounts for COM acceleration, followed
by reloading. These are isolated contact-free solves, not a full 5 ms airborne
episode or identification of the underlying geometric cause.

Whole-COM force balance independently closes to 0.000276 N RMS / 0.001011 N
maximum over all 260 holds. The narrower 140-hold focus yields 0.000376 N RMS;
these are different windows. Primary/independent analytic-versus-MuJoCo
kinematics and reductions agree on 52 comparisons / 53,131 scalar values with
maximum absolute difference 8.26e-13. These are overlapping checks, not trials.
Focus interval-observer force discrepancy is 0.000296 N RMS and same-filter
intrinsic-normal discrepancy 0.00636 degrees RMS. The subsequently filtered
controller normal differs from interval pressure direction by up to 4.499
degrees; different observables must not be called a clean observer failure.

The initial 105.525–105.530 s horizontal wheel-centre velocity change is
[4.154, 3.666] mm/s versus whole-COM [0.493, 0.454] mm/s. The later 107.139
mm/s velocity residual is much larger. A separately registered posthoc peak
addendum finds it at 105.745 s: wheel-centre/COM/relative X velocities are
-122.048/-55.847/-66.201 mm/s. From 105.530 s to the peak, signed X changes
satisfy -106.982 = -38.555 - 68.428 mm/s, a kinematic identity rather than a
causal partition. Desired up moves at 24.692 degrees/s, actual up at 30.912,
while the supplied angular-rate reference is zero. The native lean target
changes from roughly 9.3 to 5.6 degrees. Focus path stays within 8.237 mm and
native up within 1.2583 degrees, all commands unsaturated; belt commands,
rolling feedforward and preparation are zero. Opposing LQR terms partly cancel;
their sizes alone do not establish physical causal contributions.

**Decision and limitation:** Keep baseline LQR/observer/feedforward; terrain
assistance remains parked and multi-contact expansion is deferred for this
event. Narrow the next causal test to the balance-reference/holding/feedback
response after the contact transient. A proposed rate-only ablation retains
the native target-angle rule, holding, routing and gains while supplying a
consistent desired-up rate; it is not implemented or run here. I-43 changed
the target angle through smoothing too and had mixed results, so it remains
relevant rather than being presented as an untested cure. No controller fix,
full-route improvement or unique initiating mechanism is established.

**Evidence:** [I-86 report, plots, PDF, video and reproduction](docs/iterations/2026-11-28/baseline-recovery-trace/README.md).
The 301-frame 0.2x event clip covers 104.9–106.4 s; all frames decode, encoded
samples/identical geometry checked. Video 470,412 bytes, SHA256
`87cdbda5f356d68e07fc54508012f52e504828c5a4057c8aa807a027ad78264b`.
Gazebo/DART supplies physics; MuJoCo is visualization/independent kinematics
only. Production/defaults and prior frozen evidence remain unchanged.

**I-86 preservation:** Full local raw archive 172,449,228 bytes, SHA256
`47aae4ef3f0efc169b162c1baa9aeca445cb90a54689a04242baba1b1824425e`,
contains 1,335 independently size/SHA-verified project members, with restoration
inventory and external model/source/data prerequisites retained. The installed
simulator environment is not included. Compact evidence binds 70 files plus
manifest; source archive 114 members verified. Living presentation/handoff and
standalone context revision21 retain the diagnostic result and proposed-only
rate ablation. No new controller trial or test count is added by packaging.

## I-87 / 2026-11-28 / proposed: native-angle angular-rate-only recovery ablation

**Question:** Does supplying the rate of the changing native desired-up
direction improve recovery, while retaining its exact angle rule? I-86 found
a 24.692 degrees/s desired-up rate at the later velocity peak with zero angular
reference. This observation motivates a causal test, not a conclusion about
the cause. I-43 also shaped the target angle and had mixed results; retain it.

**Fixed candidate before implementation/results:** Use the minimal world
angular velocity rotating the previous native desired-up vector into the
current one over the completed 5 ms sample. Map into the actual body frame.
Do not differentiate the carried actual yaw or add spin about desired up.
Cap the raw rate at 60 degrees/s; this is an explicit simulation setting, not
hardware evidence. Apply only inside the terrain-feedback angular-velocity
reference, with a quintic 0.1 s rise over 105.4–105.5 s, full weight through
106.2 s and quintic 0.1 s fall to zero at 106.3 s. Do not smooth or alter native
angles, normal, holding feedforward, gain/drive routing, rolling/preparation
references or observer. Restore the native dropout-held velocity reference
after feedback so the rate cannot leak into rolling or preparation. Keep
causal history outside the window and make the direct rate override exactly
zero outside it; later commands/motion may differ because history changed.

**Comparison:** One fresh full 133 s N/R pair, original I-82 B060 rough-stress
Mars figure-eight, shaft start -1 rad/yaw158 degrees, original 0.30-based gains
and configuration, 0.60 m/s physical/mirror operating belt bounds. N must match
all 79 prior B060 arrays byte-for-byte before R launches. R must preserve the
inactive prefix and state/observer through its first changed applied command.
No camera, heading helper, retiming, extra estimator or production change.

**Prospective decision:** Reuse corrected I-85/I-83 native-rule recovery bands:
require at least one-second earlier primary 2 s entry, uninterrupted acceptable
motion from that first entry through 133 s, meaningful applied-command change,
and fixed tracking/balance/rotation/acceleration/clipping nonregression. Examine
the original 105.4–106.1 s velocity transient and 106.3–108 s release as secondary
diagnostics. Full figure-eight turning is included; no broader trajectory or
starting-phase claim follows one pair. One candidate, no post-outcome parameter
tuning/retry or automatic default promotion. Implemented and run stages will be
recorded separately under `results/native_rate_ablation_20261128/`.

**Implemented and registered before physics:** Canonical policy/runner and
primary scoring definitions/source are frozen, SHA256
`050f4aa894cfca53d1804c97d6d0baafeb8ac7a1a5d59d66a4be615aabea77cd`,
107 sources/73 inputs. Preflight passes. Thirteen unique policy/hook/prefix
contracts pass in the actual Gazebo Python environment; six synthetic scoring
contracts pass separately. Independent saved-record verification (six focused
contracts) and presentation (three contracts) are separately frozen before new
array reads. A supplemental same-state PRE-sync algebra audit is separately
registered and does not introduce another physical trial or test count.
N starts20:07:31UTC; R is blocked on full native all79 exact parity. No result
or candidate benefit is claimed at this running stage. The clock-gated window
is a diagnostic intervention, not a general terrain-event detector. Because it
begins before the known unloading, it may affect both contact timing and later
recovery; compare first exact versus meaningful command differences and avoid
claiming every arm experiences an identical physical disturbance afterward.

**Completed physical comparison:** Fresh N finishes20:11:59UTC with all79
arrays byte-exact over26,601 rows; R then runs and finishes20:16:29UTC. Both
observed exits0, full133 s and no physical failure. R preserves21,081 inactive
prefix rows through105.4 s; first exact applied difference105.405 s, with
state/observer history identical through that row. The closed seal binds1,508
outputs, SHA256 `b1be4d5d8d588152b7008c35941ca9049920967af75553bd6390d5c00a50bc54`.

**Outcome / decision:** STOP_CANDIDATE,70/74 checks pass. The primary first2 s
entry improves117.675→116.415 s,1.260 s earlier, and both remain good from that
entry through133 s. Preserve this benefit rather than calling the trial null.
However focus velocity residual peak107.139→278.145 mm/s and RMS48.161→75.253
mm/s worsen. Focus50 ms wheel-centre3D acceleration peak.806→5.987 m/s²;
full peak4.640→5.987 and full XY speed.257272→.294018 m/s. Four gates fail:
full acceleration, focus velocity residual, full XY speed and final-quarter
acceleration. All integrity/reference-boundary checks pass; actual clipping0
both. Timed RMS23.362→23.063 mm and full timed peak72.167→69.021 mm improve
modestly. Release106.3–108 s improves path, velocity, native-up error, spin and
acceleration. This is a sharper initial response with earlier durable return,
not an accepted controller improvement. No parameter tuning/retry or default
promotion follows this one candidate.

**Separate prospective terminal addendum:** The original full-run spin peak
could hide a tail change, so source/window were registered before ANY new
I-87 array reads. Assess131–133 s /401states with existing I-82 settling bands;
change no canonical gate. Both meet position, speed and native-up bands and
both fail only the strict spin band. Max world-Z spin6.095→6.591 degrees/s,
tail XY speed maximum.290→.414 mm/s and goal-distance maximum.970→1.419 mm.
Independent terminal reconstruction agrees20 arrays/58 numerical leaves.
Primary path-motion return must not be presented as full rotational settling.

**Intervention and interpretation:** Direct used rate peaks60 degrees/s with
four active-window cap events. Native angle/nonangular arguments and dropout
cache are unchanged; added rates exactlyzero outside the window. Same-state
PRE-sync command algebra closes4.44e-16, with peak K_omega*omega contributions
[3.209,2.034,1.029,0,0] in torque/torque/torque/belt-speed/belt-speed units.
These partly cancel other terms: summed actual requests remain unsaturated.
Component magnitudes above an input cap are not actuator-limit violations or
independent physical causal effects. Do not conflate same-state algebra with
R-minus-N same-clock motion. Independent verification matches64 signal arrays,
ten predicate arrays,1,610 numerical leaves and all74 gate decisions; these
overlap primary checks and are not extra physical trials.

The rate convention changes this closed-loop tradeoff but does not prove that
native zero-rate is a bug or the original excursion's unique cause. Desired
up comes from current inferred support: differentiating it adds feedback,
rather than an independent exogenous motion feedforward signal. Here the
candidate produces a sharper transient while later tracking the changing
balance angle more quickly. Keep native LQR/observer/feedforward selected;
the next research target is balance-motion damping/feasibility, not a claim
that another estimator or an untested smaller rate blend is validated.

**Media setup corrections, no physical rerun:** Initial preview command used
the wrong protocol filename and failed before array reads/output stage. A
source check also found the legacy renderer expected protocol_sha256 instead
of this seal's registration_sha256. Preserve the failed setup/source and use
newstage03 for metadata-only compatibility; no score or policy changes. Earlier
global-camera source and shared-close-camera stage02 remain preserved. Five
unique presentation contracts comprise the earlier3 plus1camera and1metadata
contract, not summed repeated stages. Scientific plots and encoded event/tail
frames are inspected; movies show recorded Gazebo/DART poses only.

An additional encoded-peak review initially could not find ffmpeg on PATH;
preserve its before-decode receipt/setup failure and use the existing bundled
imageio_ffmpeg executable in a new stage02. No decode, scientific score or
movie changed in the failed setup. The corrected encoded105.625 s frame shows
R velocity residual276.9 mm/s, near its true278.1 mm/s peak and earlier than
native's105.745 s peak. Both full streams decode:125 local0.5x frames and336
recovery1x frames, including the ten-second hold. Local MP4 481,602 bytes SHA256
`60f4873a2b2c5c2db62cc412daa35cff288e57a30f20ff5e8acca78ffefd913c`;
recovery MP4 1,327,734 bytes SHA256
`6898af601391870c595e16b4b7a7714361a74fd499d4cf62122aab04dafd5275`.

**Evidence:** [I-87 result, plots, PDF, media and reproduction](docs/iterations/2026-11-28/native-rate-ablation/README.md).
Production/default code and earlier frozen results remain unchanged. All new
sources and raw records remain under `results/native_rate_ablation_20261128/`.

**I-87 preservation:** Full local raw archive306,130,286 bytes, SHA256
`317bf07b9a4187b64741e192adcd67ea53131996d5c288259b4498d63c94dffd`,
contains2,298 independently size/SHA-verified project members and restoration
inventory/external prerequisites. Installed simulator environment is separate.
Compact evidence binds120 files plus manifest, source archive128 members
verified. Presentation/handoff and standalone context revision22 preserve
primary benefit, all four failed gates, terminal spin, source/setup corrections
and baseline retention. This packaging adds no controller trial or test count.

## I-88 / 2026-11-28 / proposed: bound the sampled rate-reference slew

**Question:** Can a gentler rate-only reference preserve I-87's earlier durable
return without its much sharper velocity/acceleration transient? I-87 remains
rejected and unchanged. This is one new method trial, not a replacement or
retroactive retuning of its result. Keep the native desired-angle rule,
observer/current support inference, holding, gain routing, rolling/preparation
algorithms and operating limits unchanged.

**Fixed candidate:** Retain I-87's causal minimal desired-up rotation estimate,
60 degrees/s raw cap,105.4–106.3 s active window and0.1 s quintic target ramps.
Instead of sending that weighted target directly to angular feedback, project
it onto the intersection of two world-coordinate balls at every5 ms command:
one centred on the previous applied world-rate reference with radius
150 degrees/s² times5 ms, and one centred on zero with radius
min(60 degrees/s,150 degrees/s² times the remaining nominal time to106.3 s).
An analytic two-ball projection avoids an iterative live solver. Start at zero;
the end-stop ball shrinks to exactly zero, bounding the release step too.
Use nominal control ticks to avoid accumulated-clock endpoint ambiguity.
150 degrees/s² is one prospective numerical setting, not a hardware limit,
optimal tuning or a bound on actual robot/motor acceleration. The guarantee
is sampled world-reference change per5 ms; held references are not continuously
differentiable. Body-coordinate differences may be larger as the body turns.

Project in a fixed world frame and transform the final rate to the actual
body frame for feedback only; preserve native dropout-held velocity references
as in I-87. The carried rate may have a residual component about the CURRENT
desired up as its direction changes. Report this rather than falsely claiming
exact zero spin. Do not differentiate carried actual yaw or add a heading helper.
Angles remain native, distinguishing this rate-state method from I-43's
angle-shaping trial.

**Comparison and prospective decision:** Fresh N/S full133 s native I-82 B060
eight, shaftstart-1 rad/yaw158 degrees, rough-stress Mars terrain, original
0.30-based design and0.60 m/s physical/mirror operating belt limits. N must
reproduce all79 original B060 fields; S must preserve prefix and input/reference
boundaries. Reuse I-87's primary≥1 s earlier2 s recovery entry and uninterrupted
good samples through133 s, plus native/full/focus/release/section/clipping
nonregression. Add hard final sampled WORLD reference slew/end-stop checks.
Prospectively add a terminal131–133 s spin nonregression gate:
Smaximum≤Nmaximum+max(.005 rad/s,5%Nmaximum); retain all four settling bands
separately. This new criterion does not change I-87's74-gate decision.
Compare historical I-87 R descriptively with explicit old-campaign labels;
it is not a fresh third arm. One candidate, no new-outcome tuning/retry or
default promotion. Root-owned result path: `results/slew_limited_rate_20261128/`.

**Implemented / registered, before physics:** Analytic two-ball policy and
N/S harness pass16 unique policy/hook/prefix contracts in the actual Gazebo
Python environment. Nine primary scoring contracts, nine independent contracts
and five presentation contracts have separate scopes; no full-suite claim.
Physics registration SHA256
`24f2ab0934ed3190d1296751b4aa743996848e57c7d1862bdab093b38a8c0f6d`
binds109 sources/79 inputs, including both scorer source and historical input
maps. Historical I-87 R uses its bound cached signals/report, not another
physical run. Preflight passes; N starts20:42:45.600UTC, with S gated on full
all79 native parity. Independent verification/rendering are separately frozen
before new array reads. A supplemental pre-sync command/rate audit is proposed
under its own preread receipt, not a policy or acceptance change. No new I-88
outcome or acceptance is claimed at this running stage.

**Running / verification correction before data:** Fresh N completes133 s at
20:47:16.392UTC with all79 fields exact and no physical failure; S launches
only after this gate. A source-only review of the independent verifier finds
that ordinary two-normal KKT certificates need a qualification at external
tangency: the two balls can intersect in one point, yet their normals cannot
represent an arbitrary objective residual. Preserve the original nine-contract
source/freeze. A separately registered stage02 adds a geometric singleton/
tiny-lens certificate and a synthetic tangent example before ANY new I-88
array read. Ten final independent contracts include the earlier nine, not19.
Policy, simulator, canonical scoring and thresholds are unchanged. This is a
verification edge-case correction, not a new controller trial or result.

**Completed comparison / outcome:** S completes133 s without failure at
20:51:51.601UTC; N/S exits0. S all79 prefix fields through105.4 s match N over
21,081 rows; first exact applied change105.405 s, state/observer throughthat
row exact. Closed seal binds1,512 outputs, SHA256
`8fadd58daf28dd5dc7e47d46e3f2d74757bb5c657c07ad0dd24adfe996b7b784`.
STOP_CANDIDATE,77/79 checks pass. Primary first2 s entry117.675→115.685 s,
1.990 s earlier, and both stay good through133 s. Historical I-87 R entry was
116.415 s; it is not a new arm or regraded prior decision.

Preserve the distinction from immediate recovery: fixed local first threshold
return S105.765 s is followed by reexit105.810–105.960 s. First continuous1 s
local entry S105.995 versus N106.005 differs only0.010 s (historical R105.865).
The late1.99 s benchmark improvement includes later terrain/history effects;
do not call it an isolated-kick recovery-latency gain.

Focus velocity peak N107.139→S150.457 mm/s, improved versus historical R278.145
but still over the allowed127.853 mm/s. FocusRMS48.161→56.792 (R75.253),
focus50 ms wheel-centre acceleration.806→1.980 m/s² (R5.987), native-up peak
1.258→1.626 degrees (R2.065). Earlier full-run acceleration/XYspeed peaks
remain4.640 m/s²/.257272 m/s for both, so I-87's global/quarter regressions
are removed but local motion still worsens. Timed RMS23.362→23.000 mm,
fulltimedpeak72.167→68.221 mm and finalgoal.877→.933 mm. Actual clipping0.

The second failure is new prospective terminalspin nonregression:
.106371→.114645 rad/s (6.095→6.569 degrees/s) exceeds the.111689 rad/s limit.
Both pass position/speed/native-up settling and fail strict spin. Tail XYspeed
maximum.290→.749 mm/s remains below the20 mm/s band. This gate catches a
terminal regression hidden by unchanged earlier full-run spin maxima. I-87's
historical decision/thresholds remain unchanged.

**Method verification / limit:** S reference peak24.1235 degrees/s, sampled
WORLD slew150 degrees/s²,108 projection-limited active rows,0active raw60cap
events, exactzerooutside/endstop. Residual component about current desiredup
is.001247 rad/s; body-coordinate slew151.37 degrees/s² is not the constrained
quantity. Native angles/nonangular/dropout cache checks pass. Same-state
PRE-sync K_omega*omega peaks[1.2513,.7405,.3686,0,0]; step decomposition
K_current*delta_omega_body+delta_K*omega_body_previous closes2.88e-16.
Actual shaft5 ms commandstep falls.11692→.09264 N m, but shellA rises
.01865→.05756 andshellB.00795→.02569 N m. The reference bound is not a
torque-slew or robot-acceleration guarantee. Individual feedback components
are not independent physical causes or actuator-limit violations.

Independent stage02 matches64 signal arrays,ten predicates,1,562 numerical
leaves andall79 decisions; projection geometric/KKT certificate maxresidual/
bound5.01e-16. Historical context bindings pass with no third fresh run. These
checks overlap primary scopes. Keep baseline selected; one new method trial
reduces the previous rate candidate's abruptness but does not establish an
accepted immediate recovery improvement. No outcome tuning/retry, changed
gate, production/default promotion or broader route/phase claim.

**Evidence:** [I-88 record, plots, PDF, media and reproduction](docs/iterations/2026-11-28/slew-limited-rate/README.md).
Raw records and exact sources remain under `results/slew_limited_rate_20261128/`;
older rejected results remain intact. Completed media/preservation follow below.

**I-88 media:** Both recorded-pose streams fully decode,125local0.5x and336
recovery1x frames. The133 s movie end includes the full ten-second goal hold.
Four-body/111-geom equality checks pass. Encoded105.675 s frame displays
S149.4 mm/s near its true150.457 peak105.680, not just the later smoother
frame at native105.745. Local MP4 478,231 bytes SHA256
`2b8a1a347630ccc3712770ee4e8dfd7dbd4a0e3305a0d4804f3c552b1b1f8474`;
recovery MP4 1,318,651 bytes SHA256
`84007c443da4159a69149b9d67d01b2f029a6ebc8ad3fd5f59e02213253d5259`.
No media setup failure, extra physical run or outcome-driven rerender occurs.

**I-88 preservation:** Full local raw archive361,349,331 bytes, SHA256
`636040a61c7ece4176176b97829ed9d3573e7da66e7b71d13b0f013d2c2d8e29`,
contains2,285 independently size/SHA-verified project members with restoration
inventory/external prerequisites. Installed simulator environment is separate.
Compact evidence binds104 files plus manifest, source archive128 members
verified. Presentation/handoff and standalone context revision23 retain both
the late-benchmark gain and nearly unchanged immediate1 s recovery, both
failed gates, historical-context labels and verifier qualification correction.
No production/default change or extra trial/test count is added by packaging.

## I-89 / 2026-11-28 / authorized diagnostic, implementation in progress: holding-feedforward updates

**Question / recommendation after I-88:** Retain native N and stop further
rate-reference variants for now. The normal-derived balance target and static
holding torque change together during the single-support recovery transient;
I-87/I-88 isolated rate treatment, not holding-feedforward updates. A short
causal diagnostic can separate that branch before another controller change.
At proposal this was a next step, not implemented, run or accepted work.

**Proposed matched-prefix experiment:** Compare unchanged I-82 B060 native
baseline with one branch caching the actual nonzero native support_torque
vector on the first105.535 s command, then holding only that vector through
[105.535,105.635) s. Current normal, desired angle, gains, LQR feedback, observer,
rolling references and preparation stay live. Caching at entry avoids a new
entry step; starting after105.530 preserves the initial unload/reload and first
reaction. Reproduce the complete original prefix, rather than restoring a
saved pose with missing solver history. Capture1 ms forces/states and actual
held commands through the local event. Keep original0.30-based design and0.60
operating caps. No new estimator, camera, multi-contact method or default change.

**Proposed endpoints and interpretation:** Primary endpoint105.635 s is the
recorded state before release acts. Compare first affected holds, velocity/COM
motion, native desired-up error and path distance; retain release/tail effects
separately. Reduced speed with worse balance is not a recovery improvement.
An observed difference establishes contribution in this short window, not that
the original static holding formula is wrong, that the whole late trajectory
is explained, or that holding torque should be removed. A null short-window
effect does not exonerate every later feedforward update. A deployed fix or
full-route acceptance trial would require separate evidence.

**Prior evidence retained:** I-55/I-77 held attitude and exposed balance/release
tradeoffs; this proposal keeps the native target live. I-56/I-58 already had
mixed/rejected command-governor results, so do not repeat them as untested
solutions. Static-slope holding has existing tests/Gazebo evidence on older
settings; another generic steady-slope run is less discriminating for this
specific transient. It remains useful later as a controlled regression case.
No new simulation, source change, metric result or test count is added here.

**User authorization / implementation stage:** The user authorizes the proposed
diagnostic. Implement one result-owned N/H106.5 s prefix pair with1 ms capture
105.0–106.3 s (1,300 solves/260holds), retaining the original133 s reference
program and5 ms feedback. Whole original N precision prefix21301rows/all79
fields must match I-82 B060 except its explicit final unheld-command flag;
native raw1 ms arrays must match the old I-86 trace. H caches the first native
support term at105.535 s, so that entry command itself remains exact; preserve
state/observer through the first later changed applied command. The held term
is the PRE-sync/fade/clipping support contribution at the fixed native1.0
multiplier; later pipeline effects are measured, not assumed absent.

The inherited I-76 native-feedback guard calls support_torque again after the
live command. Use a declared result-owned replacement retaining gain, native
angle and XY checks, while validating the registered used support contribution
without a second live support evaluation. The original source is unchanged;
independent analysis will reconstruct its native formula from recorded state,
normal and loads. One original command/observer/preview/support computation
per5 ms is required. This guard-scope change is not a relaxation of the intended
intervention boundary. Source/contracts and analysis definitions will be frozen
before new physics; no new outcome is claimed at implementation stage.


**Completed diagnostic / 2026-11-28:** One fresh N/H pair completes the 106.5 s
prefix in Gazebo/DART with original I-76 eight/−1 rad/yaw 158° rough-stress Mars
case, original 0.30-based gains and 0.60 operating belt caps. Original controller,
observer, native angle, rolling references and preparation remain live. Root
registration freezes 108 sources/75 inputs; actual subprocess exits are N 0/H 0.
Fresh N all 79/21,301 rows match old I-82 B060, apart from final unheld flag;
all 20 raw I-86 arrays match except caller metadata. H all-field prefix is exact
through 105.535 s, state/observer/full contact history through first changed
input 105.540 s. Initial unload/reload is unchanged. Each arm has 1,300 physical
1 ms solves/260holds and 261 preview snapshots. Both final times are
106.49999999997563 s. Completion is separate from any improvement claim.

**Primary evidence:** At105.635 s before release acts, spatial velocity error
N 41.650→H 45.681 mm/s, +4.031 mm/s; native-up0.61527→0.60245°, path distance
5.98937→5.97983 mm. H−N root velocity[−4.199,+1.297,+0.246]mm/s and whole-COM
[−1.524,+0.779,+0.509]mm/s. Native 100 ms root X change−39.687 mm/s becomes
−43.886 in H:10.6% more negative, not removal of the excursion. Path difference
−0.00954 mm is below its descriptive floor; velocity and 0.01282° up changes
exceed theirs. Floors were predeclared engineering conventions, not statistical
significance or controller acceptance. Separate release/local peak is
107.139→106.553 mm/s (5 ms earlier), native-up peak 1.25829→1.26134°; tail 106.3 s
velocity error 8.4056→8.3017 mm/s. Do not substitute these tiny later differences
for the primary endpoint or claim133 s recovery improvement from shortened runs.

**Mechanism / validation:** First changed same-state applied input differs only
by support[+0.00031436,+.00109393,0,0,0]; transition/heading/fade/clipping remain
zero through the whole active window. At105.630 support H−N
[+0.023101,+.037616,0]N m is substantially cancelled by live LQR
[−0.020907,−.032644,−.007204]N m; actual difference
[+0.002194,+.004972,−.007204]N m. These are dependent closed-loop terms, not
independent cause percentages. No clipping in the captured interval. Independent
native-formula error ≤3.33e−16;162 array comparisons/289,188 values agree within
8.26e−13. Force/COM closure RMS N 0.294/H 0.296 mN. Force×dt remains sampled
quadrature. One command/observer/preview/support/feedback call per 5 ms is
verified.28 selected contracts (12 runner,6 primary,6 independent,4 media) pass;
repeated stage runs overlap, not additional tests or a full repo suite.

**Setup/source corrections retained:** Before tests, a bound class-hook proposal
was corrected to a normal descriptor and nonfinite clock checking reordered;
no physics used the proposal. Runner stage01 tested source is preserved before
stage02 adds exact callback normal/loads. Both run the same 12 contracts. Before
new arrays, verifier adds both-arm106.5 s checks; renderer corrects an inherited
I-82 capacity receipt path and adds fixed speed-frame QA. Source stages and
receipts remain archived; no outcome/controller rule is tuned. The first
presentation PDF layout is retained alongside the corrected readable layout.
Inherited pre-validation parity flags and route labels are qualified; final
outcomes/parity/closed seal are authoritative.

**Decision / limits:** This test does not support a permanent holding freeze.
Retain original native LQR/observer/feedforward. Native updates modestly improve
immediate velocity response relative to this stale-torque intervention; neither
arm removes the later excursion. This isolates a short-window contribution,
not the complete disturbance/balance cause, a proof that the formula is always
right, or a general clearing of later feedforward updates. No full-route trial,
new estimator or production/default change follows. Preserve this negative
result as progress rather than promote a small later peak reduction.

**Evidence:** [I-89 narrative, video, PDF, reports and reproduction](docs/iterations/2026-11-28/holding-feedforward-probe/README.md).
Closed physical seal SHA256
`8ca4c5ac0fa9d7e2485b5a75feb78bf79db6fe0ef7fbf8d8ad66f9255efb818b`
binds 1,317 campaign files. Original paths, exact registered sources, compact
snapshots and full raw/video bundles are recorded in that evidence index.

**I-89 preservation completed:**97 compact evidence files plus manifest;
123-member source/diagnostic archive. Full raw archive1,955 regular members,
271,258,176 bytes, every member hash/size verified, SHA256
`903ba446d73859a20f4c38d1e5b720c66d01f855f69034a35b76ab288036ffe9`.
The181-frame MP4 decodes fully and its primary/force/speed frames are inspected.
Large raw/video files remain local in the explicitly linked archives/ZIP;
revision24 context and teammate notes summarize the negative result. Compact
PDF/report/plot evidence is tracked. No production or default files changed.

**Packaging correction:** The first compact export also copied two large raw
preview JSONs. Preserve that full local stage01 snapshot, then exclude these
repeated raw files from the final97-file compact export. Keep raw arrays in
the closed raw archive and record final packaging source separately. No physics,
analysis rule or result changes; the final visual ZIP is stage02.

## I-90 / 2026-11-28 / completed model screen, conditional gain trial stopped: local balance response

**Question:** Does the baseline's local feedback response suit the sloped,
moving configuration during the remaining velocity excursion? The controller
adapts desired lean and static holding torque from inferred contact, while
the gain library is designed on flat ground. This source fact makes a response
mismatch plausible; I-89 does not establish it as the cause.

**Proposed first step, no new physical campaign:** Reuse the closed I-86 and
I-89 native 1 ms/5 ms records around 105.52–105.75 s. Check local prediction
of velocity and attitude under the actual held inputs before using that model
to select gains. Retain the nonzero affine drift at moving states. Reconstruct
the actual feedback coordinates, heading transforms, derived rolling shaft
error and zeroed cyclic errors. Changing observer/normal/reference states add
feedback paths; a frozen-normal A−BK eigenvalue calculation alone does not
certify the live loop. Physical contact truth can evaluate the model but must
not supply a proposed operating controller.

**Conditional later experiment:** If prediction is credible, design one
coherent LQR recovery candidate with documented Q/R and a slope/contact-aware
local model. Keep the momentum observer, native target rule, feedforward,
preparation and actuator limits fixed. Hand-scaling one angular-velocity gain
is not a newly optimized LQR. Candidate parameters and numerical prediction/
performance criteria are not selected or tested in this proposal; freeze them
before any candidate outcome. Start with the same I-82 B060 eight/−1 rad,
yaw 158° case and original design versus 0.60 m/s operating-cap distinction.
Require improved local velocity recovery with no worse native-target balance,
path tracking, sharp acceleration, spin or clipping; only a successful pilot
opens other initial phases and routes. Completion alone is not acceptance.

**Prior overlaps / decision:** I-57 validated short differential input response
at other states, not this complete local balance response. I-59 found the
startup shaft-row swap negligible. I-51/I-52 changed lookup phase within a
flat gain bank and had mixed results; do not repeat that switch as a new
terrain-conditioned design. I-87/I-88 changed desired rate rather than the
feedback gain design. Keep those rejected candidates and I-89's negative
holding result. Root-versus-COM motion is a kinematic accounting identity,
not evidence that changing the controlled point fixes wheel-path recovery.

No new simulator run, controller implementation, gain calculation, test count
or accepted improvement is claimed. Selected native LQR/observer/feedforward
and defaults remain unchanged. Evidence: current
[feedback and gain construction](src/spherical_wheel/offroad_control.py),
[LQR design](src/spherical_wheel/control.py), and the
[I-89 result](docs/iterations/2026-11-28/holding-feedforward-probe/README.md).

**User-authorized implementation stage:** Begin the necessary model gate using
the unchanged EstimatedPlanePredictor. Its private MuJoCo model uses the original
B060 generated mocap-plane model and installed clipped patches; it does not
advance the measured mirror or run a new Gazebo trajectory. Use exact simulated
q/v, current inferred normal/contact point/load/friction, previous applied input
to calibrate plane offset, then the current emitted applied input for a 5 ms
held prediction. Preserve the full nonzero affine motion; no future terrain,
contact truth, forces or commands are prediction inputs. The older soft-penalty
velocity model is not substituted: its absolute offset is explicitly approximate,
and I-57 mostly validated differential input effects.

**Prospective adequacy rules:** Include all 46 holds starting 105.520 through
105.745 s, ending through 105.750 s. Translational delta-velocity RMS error must
be at most max(0.2 mm/s, 20% of actual increment RMS), maximum error at most
max(1 mm/s, 35% of actual maximum increment). For WORLD angular-velocity
increments the corresponding floors are 0.002/0.010 rad/s, with the same
20%/35% fractions. Each resolved group must improve RMS over a constant-current
velocity/rate prediction by at least 20%; unresolved groups stop the conditional
gain-design path as noninformative. Predicted versus actual up-direction
endpoint error RMS must be at most 0.01°, maximum at most 0.05°. These are
engineering model-adequacy assumptions, not statistical or stability guarantees.
All anchors, including dropouts and failed plane-load fits, enter the decision;
calibration residuals are reported rather than used to discard samples.

Freeze implementation, tests, exact input bindings and rules before prediction
outcomes. Seal predictions before endpoint scoring. Independently reconstruct
world-frame errors, rules and actual feedback/error-coordinate bookkeeping.
Any failed integrity, accuracy or informativeness gate stops this proposed
gain redesign: no gate tuning, alternative model or second trial to pass.
Passing is only permission to investigate gains, not proof of gain-mismatch
causation or full observer/reference-loop accuracy. No outcome, candidate gain
set, new physical campaign or controller/default change is claimed at this stage.

**Setup failure retained before predictions:** Registered stage01 exits 1 while
loading inputs, before constructing the predictor or forecasting an anchor.
Its clock check incorrectly required bit equality between float64 precision
timestamps and float32 compact-rollout timestamps. Source inspection confirms
save_run casts float64 log fields to float32 and that both describe the same
pre-command row. Correct the check to exact equality after the documented
serialization cast; do not widen the physical-time tolerance or shift rows.
Preserve frozen stage01, failed output/real exit/log, and exact tested source.
Add accepted-rounded-clock and rejected-row-shift contracts, then use a distinct
stage02 registration/output with unchanged model, inputs, settings and adequacy
criteria. No numerical prediction outcome motivated this setup correction.


**Completed I-90 assessment / 2026-11-28:** One successful private MuJoCo 3.16.0
batch predicts all 46 supplied native states over 5 ms each. Starts are
105.520–105.745 s, final endpoint 105.750 s. Original source logs are I-89 N,
exact I-82 B060 / I-76 eight / shaft −1 rad / yaw 158° / rough-stress Mars
Gazebo/DART; original 0.30 design and 0.60 operating belt caps. Use existing
EstimatedPlanePredictor and original generated offroad/clipped-contact setup.
All state/previous-current input/estimate guards pass, model and source arguments
remain unchanged, all predictions finite. This is 46 independent supplied-state
forecasts, not a continuous 0.230 s rollout or new Gazebo campaign.

**Result:** STOP_LOCAL_MODEL_INADEQUATE, 14/18 combined checks pass. All eight
integrity checks, both informative/improvement checks per group and both
body-up gates pass. Four dynamic RMS/max gates fail. Linear increment error
RMS 2.05645 versus allowed 0.71972 mm/s; maximum 10.45993 versus 3.90119 mm/s.
WORLD-angular increment error RMS 0.00654535 versus 0.00343109 rad/s; maximum
0.01944554 versus 0.01411006 rad/s. Actual increment RMS is 3.59861 mm/s and
0.01715547 rad/s. Remaining errors are 57.15% / 38.15%, versus 20% relative RMS
allowance. Partial utility remains: 42.85% / 61.85% better than constant
velocity/rate. Body-up RMS/max 0.00110046° / 0.00297096° and position RMS
5.74 micrometres look small because each 5 ms starts again from measured state;
pose agreement does not establish sufficiently accurate recovery dynamics.

**Where / limitations:** Worst errors occur in 105.520–105.525 s, containing
an empty-contact solve ending 105.525 s. Another ends 105.724 s. The following
20-hold early window contains no empty solve yet also misses dynamic RMS:
linear 0.776 versus 0.410 mm/s, angular 0.003519 versus 0.002310 rad/s. No
samples are excluded. All 46 plane fits bracket, 45 satisfy existing tolerance;
start 105.525 s misses by +6.02309 N (16.57092 inferred versus 22.59401 private).
That fit follows the worst prediction and does not explain its earlier error.
Current-plane/contact/solver approximations remain possible sources; this trial
does not isolate their effects, indict the observer or prove gain mismatch.

**Independent evidence:** All 20 corresponding scalar metrics and ten adequacy
decisions agree to 1.23e−15. Native feedback error and tangent-vref reconstruct
exactly for all 46 anchors; −Kerror within 2.22e−16. This checks implemented
bookkeeping, not physical correctness of gains or full closed-loop stability.
Twenty-nine selected contracts pass (9 prediction, 12 evaluation, 8 independent);
previous 7-test stages overlap and are not added. No full-repository-suite claim.

**Setup follow-up retained:** First attempted execution exits 1 before predictor
construction due the documented float64/float32 clock serialization difference.
Exact source/failure is preserved; stage02 checks exact dtype-cast identity and
rejects shifted rows. The new registration helper also briefly changed an
external I-89 stage01 path to nonexistent stage02; its pre-registration failure
and source are preserved, then corrected before freeze. Independent strict-floor
boundary correction precedes outcomes. No model, parameter or gate is adjusted
to pass; one successful 46-prediction batch follows the corrected setup.

**Decision:** Honor the model gate and stop conditional LQR gain design here.
No gains calculated, no new Gazebo controller pair, no controller/default
promotion. Keep original LQR/momentum observer/feedforward. This is a failed
model-adequacy screen with useful partial prediction, not a failed new LQR or
proof that LQR cannot improve. A proposed future design needs an adequate local
response model or a separately declared empirical method; neither is executed
in this iteration. Main registration binds 75 sources / 141 inputs; closed
seven-file prediction seal SHA256
`7217dafade5623b9eb485b4f077f16ae50b354aced72603291856416da7fa2d7`.

**Evidence:** [I-90 PDF, plot, reports, source stages and reproduction](docs/iterations/2026-11-28/local-balance-response/README.md).

**I-90 preservation completed:** 85 compact evidence files plus manifest,
164-member exact source/diagnostic archive. Full raw archive has 436 regular
members, 60,228,412 bytes, every member size/hash verified; SHA256
`7a3a2b63a858cff08bedac1168a36269ac33cd9f4fec974a33c14cafd99f7eed`.
PDF layout and scientific plot are visually inspected. The review bundle includes
revision 25 context and teammate notes. Original NPZ/model assets remain in the
explicitly named local full archive. No production/default files changed.

## I-91 / 2026-11-28 / completed, limitations remain: broader fixed-baseline trajectories

**User request:** Keep the best tested baseline, try more trajectories on the
map, and assess whether that is an acceptable stopping point. The user explicitly
requires path following, balance, goal arrival AND rotation settling. Do not
continue estimator/controller-method tuning in this campaign.

**Fixed controller / conditions:** Native I-82 B060 gain-scheduled LQR,
momentum observer, inferred-contact rolling/holding feedforward and native
120 ms geometric incoming-drive preparation. Heading is free, with no helper.
Original design/configuration/gain bank retain 0.30 m/s belt bounds; physical
and mirror operating caps remain 0.60 m/s. No gain, model, camera, contact
estimator, reference or default change. Exact simulated q/v are allowed;
live contacts/normal/load remain inferred and solver truth is evaluation-only.

**Nine planned Gazebo/DART runs:** Original I-76 straight and quarter-turn arc,
45 s each including 3 s startup/32 s motion/10 s goal hold, yaw 113°; original
figure-eight, 133 s including 3/120/10 s, yaw 158°. Each uses shaft starts
−1.0/+0.3/+0.9 rad, the same frozen Mars map/site/routes. Straight/arc retain
their moderate-terrain fixture designation; the eight remains rough stress
outside the original moderate screen. No terrain re-selection to improve scores.
Total scheduled physics 669 s. Lead eight−1 must reproduce all 79 original
B060 precision fields byte-for-byte before other launches. This identity gate
does not require performance success; all nine run regardless of performance.
One serial isolated process per case; retain actual exits and any partial or
failed outcomes. No automatic policy retry or physical-state reset workaround.

**Prospective screen:** Moving geometric path RMS/peak ≤50/150 mm, timed RMS
≤75 mm and full timed peak ≤250 mm. Native-up peak/RMS ≤10°/3°, absolute tilt
peak ≤25°, planar speed peak ≤0.5 m/s, 50 ms 3D acceleration peak ≤8 m/s².
Final 2 s must simultaneously meet goal distance ≤20 mm, XY speed ≤20 mm/s,
native-up error ≤2°, absolute tilt ≤15°, AND total platform angular-speed
norm ≤0.05 rad/s. The last condition is frame-invariant and includes yaw and
tilt rotation; the historical world-Z-only spin band is separate descriptive
information. There is no required yaw direction. Saturation duration, transient
spin and recovery bands are retained rather than hidden by endpoint averages.
These are engineering demonstration preferences, not hardware/stability limits
or a substitute for the user's video review. Only all nine required case screens
qualify the complete suite; completion alone is not acceptance.

**Prior limitation disclosed:** Old B060 eight−1 retains about 6.095°/s final
world-Z spin, already above 0.05 rad/s (2.865°/s), so strict settling is a known
challenge before this campaign. Do not treat rediscovering that as a new cause,
omit it or loosen rotation requirements. The larger cap is best tested on one
case, not established as universally best across phases/routes.

**Evidence plan / status:** Runner and fixed numerical definitions are frozen
before physics; downstream analysis, independent verification and media sources
register separately before reading new arrays. Preserve all79 precision fields,
rollouts and original command/contact guards, with no new 1 ms trace capture.
Create per-route three-phase full videos including goal holds, per-case metrics
and all failed screens. No completed run or acceptance result is claimed here.

**I-91 execution setup follow-up:** The lead completes all 133 s / 26,601 rows,
with no physical failure and exact equality of all 79 old B060 fields. This also
validates removal of the earlier optional 1 ms trace instrumentation. Original
outcome, capacity receipt, parity receipt and manifest are written successfully;
then the final stdout JSON print raises TypeError on numpy.bool_, yielding
actual process exit 1 and stopping the launcher. Preserve that exit/traceback
and exact tested stage01 source; do not describe it as a failed physical run
or silently rewrite the process result.

Root independently verifies all 540 original manifest members and the complete
parity/outcome receipts before reusing that lead. Correct only final console
serialization through the existing safe conversion, adding one real-console
contract. Thirteen unique runner contracts pass (12 overlap stage01). No physics
rerun is needed. Stage02 registration binds 101 sources/80 inputs, the completed
lead/recovery proof and unchanged numerical definitions before the remaining
eight launches. Lead source remains stage01, later wrappers stage02; the minimal
diff changes no controller, model, reference, operating cap or gate. Retain
original launch completion metadata and a separate resume receipt. The final
seal must retain the lead's actual exit 1 alongside valid scientific completion.


**Completed I-91 suite:** All nine original map/route/phase cases finish their
full 45/45/133 s schedules, including all goal holds, without physical failure.
There are nine physical episodes, not a tenth lead retry. Eight process exits
are 0; lead exit 1 remains a documented final-console error after valid records.
Closed seal binds 4,894 files; source/model/gain/criteria unchanged. Exact
26,601-row/all79 lead reproduction validates the selected B060 baseline.

**Required result:** LIMITATIONS_REMAIN. Seven of nine hold final-two-second
position/speed/balance; two also meet full angular stop; only arc +0.9 passes
all motion and required settling checks. All final goal samples are within
13.245 mm, which is not the same as being stopped. No case is omitted and no
threshold is relaxed. Full angular norm rather than only world-Z is the user's
required rotation test; no target heading angle is imposed.

**Per-case path/goal/rotation evidence:** Moving geometric RMS/peak mm, final
goal mm, final2s total-angular maximum deg/s, then position/speed/balance stop and full stop:

- Straight−1: 39.53/151.01, 8.001, 16.965; no/no.
- Straight+.3: 32.57/124.60, 1.265, 17.259; yes/no.
- Straight+.9: 18.32/59.72, 2.131, 16.742; yes/no.
- Arc−1: 10.91/33.38, 1.956, 28.950; no/no.
- Arc+.3: 7.75/25.33, 13.245, 4.811; yes/no.
- Arc+.9: 13.54/39.13, 7.279, 0.207; yes/yes; all screens pass.
- Eight−1: 15.20/44.29, 0.877, 6.148; yes/no; only rotation fails.
- Eight+.3: 32.21/231.45, 0.354, 3.124; yes/no.
- Eight+.9: 32.76/228.55, 7.066, 2.846; yes/yes, earlier motion fails.

**Transient and stopping limitations:** Eight+.3/+.9 timed peaks 291.47/297.67
mm and speed peaks .649/.643 m/s fail their fixed bands. +.9 native-up peak
10.237° also misses the 10° band; its angular stop is narrowly below 2.865°/s,
not robust all-objective success. Straight−1/arc−1 final2s XY speed peaks
46.6/79.4 mm/s fail even with small final positions. Straight−1 geometric peak
misses 150 mm by about 1 mm; preserve that numerical failure and its substantive
stopping failures. Actual clipping durations: straight−1 .145 s, straight+.3
.010 s, eight+.3 .720 s, eight+.9 .675 s; others zero. No causal attribution
of every departure or spin to clipping follows. Average geometric/timed RMS
bands pass all nine, but endpoint/mean performance does not erase transients.

**Independent checks / tests:** Independent integrity checks pass for all nine cases, and the
common gain-library identity passes. Primary/independent agree on 171 scalars and
117 corresponding decisions, maximum discrepancy 6.64e−12; not extra tests.
Forty-two unique selected contracts pass (13 runner,13 evaluation,8 independent,
8 media); prior stage reruns overlap and are not added. Full-case completion,
valid evidence and acceptance remain distinct. No full-repo-suite claim.

**Decision / presentation:** Keep the requested baseline fixed. This is useful
reproducible map traversal/near-goal-return evidence with one clean fully accepted
arc case, not broad reliable satisfaction of path/balance/arrival/rotation.
It covers the original tested map patch, not the entire yard; the eight remains
rough stress. Do not hide phase sensitivity or claim the observer/controller
cause from this descriptive campaign. No new controller, estimator, reference,
terrain selection or parameter tuning follows. User visual acceptance and the
choice to stop project iteration remain separate from the failed full screen.

**Evidence:** [I-91 videos, findings PDF, all cases and reproduction](docs/iterations/2026-11-28/baseline-trajectory-suite/README.md).

**I-91 preservation completed:** 157 compact evidence files plus manifest,
218-member exact physical-source-stage/diagnostic archive. The raw physics/source
archive contains 5,379 regular members, 537,553,471 bytes, every member size/hash
verified, SHA256
`1db5435f14cd3722c7669ed64fdfa0b05d7b4fabc35f44b5dbd52fd25a94181b`.
It includes frozen gain cache and both simulator plugins; final encoded media,
display scene/QA and later human annotations are supplied separately in the
review ZIP/compact receipts. All three 2× full videos decode 451/451/1,331 frames
(2,233 total), with 17 encoded peak/tail stills visually inspected and 9/9 actual
goal holds retained. All nine display geometry checks (four named robot bodies,
111 geoms) pass. Findings PDF/plots inspected; teammate context revision 26 and
presentation notes retain all failed cases. No production/default files changed.

## I-92 — distinguish the four observed baseline video events

**Date / status:** 2026-11-28; implemented and analyzed retrospective diagnostics;
baseline retained. No new physical experiment or controller candidate.

**Question / hypothesis:** The user identifies sudden late-eight departure,
the +0.9 rad robot pausing across the gap, and sideways straight-path motion.
Does belt traction, changed hemisphere contact/lean, bad allocation or another
baseline mechanism explain each? Verify saved data rather than treating similar
video motion as one cause. The typed +9.0 phase is the video's +0.9 rad.

**Conditions / comparison:** Closed I-91 B060 native Gazebo/DART records,
original gain-scheduled LQR, momentum observer, inferred-contact rolling/holding
feedforward and 120 ms geometric preparation. Body q/v is exact simulation state;
live contacts/loads/normal remain inferred. Original configuration/gain design
0.30 m/s, physical/mirror operating belts 0.60 m/s. No heading helper, camera,
dynamic forecast, estimator replacement or default change. Control 5 ms,
physics 1 ms. Original moderate straight/yaw113°/45 s and rough-stress
eight/yaw158°/133 s; all three shaft starts −1/+0.3/+0.9. Fixed first diagnostic
windows straight16–25 s, eight100–106 s and gap25–45 s, plus labelled follow-up
anchors after inspecting those histories. User frames physical20.80/22.40,
35.40 and103.90 s; 2× playback does not change the physical clock.

**Implemented / evidence rules:** Registered exact diagnostic sources and sealed
input hashes before each numeric reduction. Read saved arrays and evaluate known
model kinematics/Jacobians only; no dynamics integration/contact-force solver or
new controller update. Straight stateless support reconstruction reproduces
logged inferred loads/points exactly. Pair current state with preceding held
input; new displayed command acts afterward. Separate pressure-by-family truth
from dominant inferred HUD label. Thresholds locate descriptive events; no new
physical acceptance or adoption gate. No trial is promoted by this analysis.

**Late-eight observation:** +0.3 returns to shell at102.575 s, exceeds2° native
up error102.890, lateral0.05m/s103.105, renewed physical belt pressure103.220.
The lateral crossing precedes that pressure sample115ms. +0.9 returns102.115,
exceeds2°102.565; lateral/belt crossings share102.760, unresolved within5ms.
Desired up changes only0.0030°/0.0023° by the two up-error crossings. This starts
as loss of tracking of an almost fixed lean, not a sudden requested lean change.
Subsequent real shell/belt switching includes LQR-dominated belt requests near
1.8m/s, clipped0.6. At103.900, actual pressure is shell B9.84N / shell A18.20N
for+.3/+.9, while inferred support is belt B/A. Preceding belt speeds
.373/.342m/s differ from the HUD's newcommands; +.3 preceding command is
preparation, newrequest1.075 reflects switched feedback. Inferred belt onset
103.210 precedes physical103.220 in+.3, so simple late estimation/computation
delay is not established. Coupled balance/contact-mode/saturation sequence is
observed; isolated force cause remains open.

**Gap observation:** +.9 has actual loaded rim points at carrier-local
x=+9.9955/−10.0045mm, matching ±10mm gap boundaries. At35.4, shell A/B loads
3.165/14.974N; inferred3.141/14.957, equivalent-point error0.195mm. The dominant
shell B HUD hides a second loaded rim, not a failed observer detection. Both
belts zero; nonzero motor torques unsaturated. Speed<1mm/s with reference>10mm/s
from28.115–38.400s, then escape (118.3mm/s at40s). This is real meaningful
simultaneous support. Averaged XY map condition1.16 is well conditioned, but
does not enforce both full3D contacts. Native reference implies opposing
vertical rim point velocities+1.891/−1.521mm/s; best3D joint fit with zero body
angular reference still has2.405mm/s combined residual, versus native2.431.
This suggests contact compatibility matters, not proof of permanent wedging
or a complete torque explanation for the pause. Individual normals/forces are
missing; shared-normal projections are approximate, full3D residual independent
of normal choice. Movement with body rotation/support transfer/slip remains possible.

**Straight observation:** At20.8 all phases physically load shell B, even where
the HUD has nonzero belt speeds. At22.4 −1/+.3 still load shell B; +.9 really
loads belt B18.190N and moves back toward the path (crosserror+47.0mm,
crossvelocity−34.2mm/s). +.3 is recovering in both frames. The histories differ:

- −1 repeats seven >20rad/s reference rows20.430–20.585. At20.585, raw
  shaft/shell B references+26.056/−91.896rad/s, mapcondition571.82, correct
  support andpoint error0.140mm. Joint-rate LQR requests+5.473/−7.324Nm; total
  +4.741/−7.190 clips+1.5/−.6Nm. Direct comparison with actual I-77 causal native
  data establishes exact q/v/request/reference/pressure prefix through20.995s;
  emitted belt command firstdiffers20.685, state21.000. Existing old.30-cap
  cluster intervention reduced20.4–24s peak148.934→21.979mm. This supports an
  initiating contribution, not a new.60 causal trial or a universal cure.
  Current departure peaks151.014mm at22.575.
- +.3 has earlier18.940s condition822.12, references+5.680/−18.306rad/s and
  shell B request−1.283Nm clipped−.6. Later transfer oscillation precedes
 124.601mm peak at20.560; separate contributions remain unresolved. Old/current
  q/v/pressure are bit identical throughout45s despite43changed emitted rows;
  six coincide with contemporaneous belt pressure. Do not call all unloaded or
  infer interval traction from the precommand pressure snapshot.
- +.9 has condition<4.08 andjointreference<2.114rad/s over16–25s. At20.470,
  crossspeed129.7mm/s, actualshell B7.619 versusreference1.688rad/s, correct
  assignment, bothbeltszero, no clipping. Firstbelt pressure20.855 after
  departure begins. Peak59.718mm at21.830;22.4 is recovery. Excess shell/body
  motion is established; its full preceding force cause remains open.

**Independent checks:** Six full-case preceding-input, command-component and
clipping identities pass, with twelve exact frame selections. Known-model
pressure-point motion decomposes into root translation, horizontal angular
motion, vertical spin and shaft/shell rotation; identities close within1.11e−16m/s,
independently reviewed. At straight20.8 all loaded shell point XY speeds<.5mm/s
despite lateral root motion. At eight103.9 measured shell rotation balances most
of lateral translation kinematically. This is not independent force attribution;
belt material speed omitted in carrier-point rows must not be called full slip.
Straight reconstruction covers5,403 sampled rows, not new simulations or test
cases. No new full-repository suite claim. All reports/plots/PDF, links and
archive contents checked; source/input integrity retained.

**Limitations / setup history:** Last-physics-solve pressure sampled every5ms
does not provide complete1ms interval force history. Missing per-contact normals
and force vectors prevent signed belt-traction partition or unique causal
ordering between samples. No computation-delay conclusion. A bare `python`
cosmetic edit in the gap task exited127 before changing source; registered
analysis then ran in the existing environment. Summary PDF stage01 is retained;
its exact source was preserved before stage02 added finished per-phase straight
findings. Earlier results were not overwritten.
The final Git whitespace check flagged registered CSV CRLF line endings; retain
those bytes and rerun with CR-at-EOL allowed, keeping ordinary whitespace checks.

**Outcome / decision:** User's two-rim pause is verified; belt-only explanations
for all lateral motion are unsupported. Retain separate reference-feasibility,
gap compatibility and balance/contact-mode questions. Baseline stays fixed;
I-91 nine completions and1/9 full-screen acceptance remain unchanged. No new
controller, estimator, tuning or physical campaign follows automatically.

**Evidence:** [I-92 findings PDF, timelines, exact reports, sources and reproduction](docs/iterations/2026-11-28/video-event-audit/README.md).
Compact evidence is tracked; complete local audit bundle/member bindings are
identified in that index's curation receipt. Original I-91 physical recordings
and their immutable archive remain separate.

**I-92 preservation completed:** 62 compact evidence files (6,681,356 bytes);
238-member complete local audit bundle, 8,872,085 bytes, SHA256
`9256e4a024eb189663efc7117bf84ee7602893b6d5a15fa7d5f319fde8e809f5`.
Every archive member and compact file size/hash verified; 36 Markdown file links
resolve. Final six-page PDF has three narrative and three plot pages; narrative
previews and scientific plots visually inspected. Independent frame-pressure
comparisons and read-only source/narrative review agree. This is evidence QA,
not additional controller trials or full-repo test-suite counts. Context revision
27 and dated presentation notes retain the distinctions and unresolved causes.

## I-93 — proposed belt-load sensing to verify support assignment

**Date / status:** 2026-11-28; proposed only. No implementation, offline replay,
new simulation, sensor model or hardware evidence.

**Question / hypothesis:** The user proposes a sensor beneath each belt module
to verify load-bearing contact and prevent departure. Could measured belt load
improve inferred shell/belt routing and handover while retaining the baseline?

**Change proposed / conditions:** Add per-belt measurement constraints upstream
of shared contact records used by rolling feedforward, LQR load weighting,
holding torque and preview. Retain unloaded belt preparation; do not simply
gate final belt commands off. Distinct on/off thresholds, confidence and smooth
handover are proposed, with no parameter values selected. The sensor must
isolate each belt's load path; current belts are merged carrier geometries,
not separately instrumented modules. Account for weight/inertia/drive reactions;
measured module reaction is not automatically ground normal load.

**Evidence / limitations:** I-92 identifies real mode disagreement, but initial
lean loss can precede renewed belt contact. Straight reference singularity has
correct contact assignment, and the gap pause has accurate two-rim estimates
with no belt load. Belt sensing is not a demonstrated cure for these separate
issues. External mounting/contact-classification references support principles,
not performance or robot-specific thresholds.

**Proposed comparison / decision:** First a saved-state action audit with only
ideal simulator belt loads added to the current estimator, labelled oracle and
not a realizable sensor. Replay cannot prove trajectory benefit. If useful,
register a matched baseline/ideal-routing live comparison, then consider a
realizable noise/delay model; retain I-91 motion and rotation-settling screens.
No experiment is run or promoted in this discussion. Baseline remains I-91 B060
Gazebo/DART native, original gains/design and 0.60 m/s operating belts; inspected
repository `8249bb5`. Nine completed routes / one full-screen success unchanged.

**Evidence / reproduction:** [I-93 design proposal, source inspection and references](docs/iterations/2026-11-28/belt-load-sensing-proposal/README.md).
Documentation links/source locations checked; no new experiment reproduction
command or test count exists. The proposal is distinct from completed I-92.

## I-94 — moving two-rim normal-hold causal probe

**Date / initial status:** 2026-11-28; preparing an isolated diagnostic after
the user requests solving both the gap pause and controller-side deviation.
No result or accepted change at this registration.

**Question / source finding:** Native already supplies two rim records and
stacks separate world-XY rolling rows. I-92's averaged map was a conditioning
diagnostic, not the actual complete native solve. `_rim_support` deliberately
requests axial-normal hold when both shell shares exceed 5%, support lies near
the gap and actual speed is below 0.02 m/s. This protects stationary balance
without distinguishing a robot trying to travel. Could that hold prolong the
moving stall? Historical stationary gap offsets and anti-tipping behavior are
relevant prior evidence, not proof of the current cause.

**Registered design:** One native45s prefix, then one matched treatment, original
I-91 eight +0.9/yaw158° rough-stress site, B060 operating caps, original gains,
LQR, observer, contact records, feedforward and 120ms preview. In [25,40)s only,
when nativehold is true and requestedXYspeed>0.01m/s, suppress only hold_axis in
ContactEstimator.update. Keep 0.2s rim filter and all other settings. Time gate
isolates the event; not a general controller policy. Filter change may affect
lean/holding/preview, so not a lean-only ablation. Require native all79 I-91
parity through45s, terminal-mask exception, before treatment. Freeze source,
definitions and preflight before new physics; preserve exact prefixes/first
effect and optional1ms force trace. No sensor or joint-reference fix combined.

**Outcomes specified before physics:** lowmotion spans (<1mm/s actual,
>10mm/s requested) in25–40s, fixed focus27.5–40, state40 before release and45
after release. Report path/timed error, own/saved-native up error, absolute tilt,
speed/acceleration/full rotation, jumps and clipping. No new adoption gate;
45s of133s cannot establish arrival/settling. Preserve regressions and no tuning
after outcomes. Earlier mixed/rejected broad methods remain separate.

**Evidence:** [I-94 question, protocol and source distinctions](docs/iterations/2026-11-28/gap-hold-probe/README.md).
Primary source/definitions registered before physics; full runner/preflight
and completed evidence will be appended when available. Baseline unchanged.

**I-94 completed — causal benefit with retained regressions:** Two actual exit-0
45 s / 9,001-row Gazebo/DART prefixes complete without reported physical failure.
Native all79 I-91 fields reproduce exactly, apart from the registered final
held-mask shortening. Both arms record12,500 completed1ms solves/2,500holds.
105source/87input hashes remain unchanged; physics protocol SHA256
`493554389ebb4ce1112b746b3a5fa4b2293870961081d99c723ff9dd2a8cdfef`.
The1303-file campaign seal SHA256 is
`17e89657ba76ecfe046f0858c19b953a55ca8de25d2fd0636520619a793afe0b`.
No production/default files changed and no other physics trial was launched.

The first changed command/filtered normal/reference is27.905s; physical state
first differs27.910s. Physical/observer inputs match through the first changed
command state. Only291commandrows suppress the nativehold flag. Near-stationary
sampled span falls **10.285→1.155s** (28.115–38.400→28.115–29.270); sampled
occupancy10.290→1.165s in25–40. Primary path-distance peak in25–40 falls
**86.536→14.633mm**, timedpeak**227.313→38.845mm**. At40s timederror
129.618→14.264mm. The held-normal rule and its downstream normal/lean/holding/
preview response causally contribute to the long pause in this case. This is
not evidence that released raw direction is a more accurate terrain normal.

Tradeoffs are material: whole45s absolute tilt8.377→11.373°,50ms acceleration
2.214→5.204m/s²,full angularspeed33.29→59.57°/s,clipping0→0.380s on shellB.
45s timederror worsens6.759→23.863mm. Own-target up-error improvements must be
qualified by9.055° peak to saved-native target; its target changed. Candidate
angularpeak41.305s andaccelerationpeak42.040s are after the interventionwindow.
Both arms already request/passholdfalse at39.995/40/40.005, so clock restoration
does not directly flip a flag there. Later closed-loop histories differ; do
not attribute those peaks automatically to an abrupt40s release. Full45s
geometricpeak stillimproves95.380→34.556mm. Keepbenefitsandregressions together.

New native force context: in fixed30–38s all admitted contacts are shell-only,
no belt/body rows and no admittedzero-pressure nonzero-tangent rows. At35.4
normal pressures3.165/14.974N andall6normals identical; nativeholdtrue. Allsigned
vectors were retained irrespective ofpressure. Twozero-pressure tangential
shellB rows occur at earlier28.115s entry, so do not extendthefixedwindowabsence
toall entry instants. Independentspotcheck ofthese frame/window summaries
matches exactly. Force samples are not labelled exact solver impulses.

Independent validity checks pass: nativeparity, candidateprefix/firsteffect,
holdpolicy/normal/clock records andboth12500substep inputalignments. Primary
andindependent agree on115comparable scalar quantities to2.66e−12. Four
arithmetic/timing contracts plus10runner contracts are distinctselectedscopes,
not fullreposuite orextraphysics. Accelerationwindow definitions differ near40:
primary ends-in-window vsindependent bothendpoints-in-window; nativeafter40
maxima1.857/1.334m/s² differ for thatdeclaredreason. Main table uses common
wholeprefix2.214→5.204. Preservebothdefinitions,not a fabricatednumericalmatch.

**I-94 decision:** Mechanism demonstrated, ablation experimental andnotadopted.
45s is part of theoriginal133sreference, not arrival/settling acceptance. Keep
nativecomparison andI-91score unchanged. Nextdesign is an explicitbounded
posture/loadtransfer for persistenttwo-rim travelstall, retaining estimator's
reststabilityprotection andsmoothreturn. Configuration trigger, direction,
amplitude/rate/limits andall-phase/full-route validation remain proposed,
notimplemented. Neither late-eightdeparture nor straightreferencefeasibility
is claimed solved. No shell force sensor isneeded to identifythis rule's effect;
the I-93 sensorproposal remains separate anduntested.

Three-pagefindingsPDF/plot andrecorded-posecomparison preserveboth sides.
Originalpre-outcome27–42sclip retained. A separatelyregistered posthoc extension
through45s shows laterregressions, withselection explicit. Its firsttailstage
had a misleading final45s caption sayingtheunheldcommand acts afterward;
preserveit andcorrectonlythatterminalcaption in a newmedia stage. No data,
physics or metric change. The finalmovie is thecaption-correctedextendedstage.

**I-94 preservation completed:** 96 compact evidence files (4,289,095 bytes),
121-member exact source archive and 1,838-member complete local project bundle.
The full bundle is112,925,068 bytes, SHA256
`2974c6a046881c6d61522a7a4c522498772254e702dfb038d1df3deef17b9dde`;
every member size/hash verified. ReviewZIP includes final caption-corrected
361-frame/18.05s movie, PDF, reports and context. Original301-frame clip and
both tail-source stages remain; overlapping frame counts are not added.
Three-page PDF, scientific plot and encoded later-motion frame inspected.
Compact/link/source/archive checks are evidence QA, not new physical tests.
Context revision29 and dated presentation notes retain the tradeoffs.

## I-95 — explicit gap transfer and command-aware joint references

**Date / initial status:** 2026-11-28; implementation/prephysics validation in
progress after the user explicitly authorizes fixing both gap and deviation.
No physical outcome or adoption is claimed at this registration.

**Questions:** Can deliberate bounded posture transfer leave the gap while
retaining estimator rest protection? Can limiting only the travel joint-rate
reference by its current LQR command effect remove the identified burst without
cutting measured-rate damping or balance feedback? Keep the two mechanisms
separate in the initial comparisons; do not call all other departures solved.

**Implemented design:** New opt-in pure modules and result-owned adapters;
existing native core/defaults unchanged. G uses inferred two-rim loads, geometry,
requested/actual motion, persistent entry and latched direction, with bounded
posture/rate, smooth return, timeout and safety guards. Estimator hold remains
native. R intersects current five-input bounds for scalar joint-reference
fraction, preserving all other error/command terms. No feasible scalar triggers
an explicit native fallback, not a false feasible claim; synchronization/fade/
clipping remain evaluated. Raw and actual used references/commands must be
exported consistently and checked by candidate-aware guards.

**Planned conditions:** Original I-91 B060 Gazebo/DART native LQR/observer/
feedforward/120ms preview, .30 design/.60 operating belts, original gains and
torque bounds, 5/1ms control/physics. Initial native/G eight+.9,yaw158°,45s
prefix of133s originalroughstress; native/R straight−1,yaw113°,full45s original
moderate route. No extra sensor, map, heading helper or dynamic predictor.
Require all79 nativeparity, declared terminalmaskexception fortruncatedeight,
strict treatmentprefix/firsteffect andbeforephysics source/definition freezes.

**Prospective screen:** G sampledgapstall<=5s and25–40timedpeak<=.7native;
R20.4–24geometricpeak<=.5native. Freeze paired tracking/balance/acceleration/
rotation/clipping/endpoint allowances before launches. Preserve fullI91 strict
stopping failures separately. Only initial benefit+safety success authorizes
conditional broader regression, not adoption; failed branches do not silently
retune. Fullroute/allphase andcombined interaction remain required before a
generalfix claim.

**Evidence:** [I-95 initial scope and comparisons](docs/iterations/2026-11-28/gap-recovery-and-reference/README.md).
Module settings, test receipts, exact protocol/source snapshots and physical
outcomes will be appended after validation; earlier rejected approaches remain.

### I-95 completed follow-up — 2026-11-28 / analyzed, both candidates rejected

**Comparison/evidence:** Four full45s Gazebo/DART episodes complete under the
registered native I-91 B060 setup: straight−1 N/R and eight+.9 N/G. The eight
remains a45s prefix of133s. Both fresh natives reproduce all79 original fields
(with declared shortened terminal-held mask for eight). Protocol frozen_stage03
SHA `53261e2006dd806452f080b89df42deb00de00098ec771b5f20e452231ff5f17`;
completed campaign seal2648files SHA
`ff2a8a2b324ac6406913f3d8523c5092233d9becb9a870fc55b9c15692fb9e07`.
Source/settings unchanged after physics. Independent shared reductions agree:
R296scalars/17decisions; G266scalars/11decisions, max discrepancy8.88e−16.

**Observed R outcome:** 20.4–24s path departure151.014→68.622mm; wholepathRMS
33.850→15.102mm. Final2s goalmax10.619→1.511mm and speed46.562→.108mm/s
improve, but totalrotation4.701°/s still fails2.865°/s. Wholeacceleration
4.613→6.740m/s² exceeds fixedpaired5.074. Firstcommand/state20.430/20.435s.
At32.120s acceleration peak the scale has long returned to1 (lastchanged20.815s);
posthoc31.8–32.4 shows mode/gain changes with correctbeltA. No direct scale-recovery
pulse cause is established; altered history matters. R mutates the joint-rate
reference before native feedback/nominal integration, so is not an exact rerun
of the older feedback-only I-77 ablation.

**Observed G outcome:** Stall10.285→2.815s,25–40timedpeak227.313→83.436mm,
wholepathpeak95.380→42.162mm improve. Five paired failures: tilt8.377→11.391°,
acceleration2.214→5.655m/s², rotation.581→1.093rad/s, clip0→.310s,45timederror
6.759→37.857mm. Firstcommand/state28.345/28.350s. Posthoc return31.190s/idle36.520s;
offsetonly.000407° at38.285tiltpeak, native target11.052°. Later target-rate
peaks172.867°/s despite negligible extraoffset. Correct contact at laterpeaks
does not prove complete forcecause; a bounded extraoffset does not bound the
moving native target, holding terms or actual motion.

**Setup/test record:** Five process attempts total, four physical episodes.
First setup rejected repeated access to the same cached plant and exited1 before
any command (counts{}); preserve campaign/ separately. Correct same-object guard,
new frozenstage03 and completedcampaign_stage02. Prephysics evaluator tuple/key,
fakefixture acceleration, R tolerance-edge and export corrections are preserved.
Final focused scopes: G9, R10, runner8, independentmetric4; earlier overlapping
passes are not extra tests/fullsuite. Bothmovies451frames/22.55s show0–45s at2×;
Rincludesgoalhold,Glabelsprefix. Finalunheld caption is correct.

**Decision:** Both `STOP_FEATURE_INITIAL_REGRESSION`; no broader/combined I-95
runs or default promotion. User goal of robust gap/deviation fixes remains open.
Preserve opt-in modules and unsuccessful evidence. Late-eight R would firstact
103.615s after102.760s departure; investigate gain lookup as a separate I-96
hypothesis. [Completed results and media](docs/iterations/2026-11-28/gap-recovery-and-reference/COMPLETED.md).

### I-96 — 2026-11-28 / implemented, preregistered causal probe running

**Question:** Does interpolation through missing shell calibration poses cancel
restoring feedback during the original late-eight+.9 departure? Known saved-state
shadows reconstruct nativeK exactly and show a sign change in the combined direct
motor roll proxy after restricting samples to the current shaft-lever branch.
That proxy is not the full ground-coupled plant or a stability proof.

**Change/conditions:** Time-gated[101.8,104.2) shell lookup restricted to existing
contiguous calibrated samples with cos(calibrationphase) sign matching measured
cos(shaft); native phasecoordinate, beltlookup/loadweights, ordinaryshaftrow,
reference/error/observer/feedforward/preview/bounds unchanged. Nearzerolever or
missingbranch has explicit nativefallback. Same I-91 eight+.9/yaw158°,full133s
N/S, .60operatingbelts,5/1ms; capture101.8–105.3s1ms solvedcontactdiagnostic.
Full nativeall79 equality required beforeS. Fixed windows101.8–104.2,104.2–106.5,
101.8–106.5,full133andfinal2; full I-91screen remains reported. Timegate isolates
cause, not deployable policy. No post-outcome adoptiongate.

**Prephysics evidence:** Featurestage01 timing issue preserved; accumulatedfloat
clock would skip101.8/include104.2. Stage02 uses integer controlindices
20360≤i<20840, no gainpolicychange. Eleven featurecontracts (7lookup,4adapter)
and6runnercontracts pass, separate scopes. Native/S physics-env preflights exit0.
Protocol109sources/91inputs SHA
`a87e772685a4a2dbe979cd68c0dba07b3dff56a605bdfadaadc7da571d5e42c7`.
Primary code/definitions and fixed event100.5–106.5/goal123–133 videos registered
before new outcomes. No completed outcome claimed in this entry.

### I-96 interrupted attempt — 2026-11-28 / preserved, no S outcome

Fresh N reaches133s/26601rows and reproduces all79 original fields exactly.
The initial launcher/S process then disappears with observedstatus143 after
lastlogged131.995s; no S arrays, featureledger, summary or outcome survive.
No traceback or physicalfailure is recorded. ExternalSIGTERM is consistentwith
status143, but initiator/cause is unknown; do not claim a proven tooldeadline,
OOM, robotfall or completedphysicalresult. Preserve originalcampaign/seal and
attemptedcommand. Same frozenprotocol/source/parameters authorize S-only retry
in a newoutputdirectory using completedvalidN. No baseline reroll or outcome
selection; this repeats an interrupted unscorable execution.

Afterlaunch butbeforenewarrayreads, root found the frozenprimary gain-change
count reads an outerrowkey although the featureledger is nested. Preserve
originalboundevaluate.py/stage01 byteexact. Separateregistered evaluate_stage02.py
corrects only the nested diagnosticaccessor; windows/metrics/gates/policy
unchanged. Latercodeisnotdescribedasprephysicscode. Independentverification
is separately registeredbeforearrayreads and checks the actual nestedledger.

### I-96 completed follow-up — 2026-11-28 / analyzed, restriction rejected

**Physical evidence:** Two valid full133s/26601state scientific recordings:
originalcampaign/eight_p090_N and campaign_stage02/eight_p090_S. Both exit0,
no reportedphysicalfailure; Nall79originalfields exact. Interrupted first S
remains separate/unscorable, not a third completedrecording. Retrysource,
protocol/window/parameters/inputs unchanged. Originalcampaignseal1298files SHA
`98596064f817943df43343e9299eb2a382d66e662a765c5b1354739d243b20a3`;
retryseal658files SHA
`3c73ebd28871de5c9cac3ea95c2da39fa6ca01caa07bd6842f2f87d8b581b320`.
Sstrictdeclaredgainmap/reference/observer/source guards pass. The inherited
nativefeedback boolean is qualified forS, not a claim unchangedlookup.

**Observed result:** Gainchanges218rows, firstcommand102.115/state102.120s.
Event101.8–106.5 pathpeak228.549→235.000mm, nativeup10.237→10.782°, absolute
Tilt14.435→15.220°,50msaccel6.971→8.982m/s²,totalω4.243→5.020rad/s worsen.
Wholeclip.675→1.070s. Fulltimedpeak297.669→264.468mm and final2s goalmax
7.066→.387mm/totalω.049673→.011785rad/s improve, but both already pass strict
finalstop. Bothfail fullroute movingpath/fulltimed/nativeup/planarspeed screens;
S adds accelerationfailure against original8m/s². Completion!=acceptance.

**Interpretation/decision:** Reject simple topology/lever-branchrestriction;
no broadening/defaultpromotion orposthocretuning. Correcting a directreaction
signproxy by swapping a wholefamilymatrix does not establish improvedtransients.
All nonordinaryshaft rows/columns, includingbeltfeedback, change. Fullcoupled
plant, othermatrixentries, weaklever and changedcontact/preparationhistory are
not isolated. This result does not prove nativebankadequate orwrongcontact is
solecause. Earliergapunchangedbeforewindow; usergoalbothrobustfixes remainsopen.

**Gap follow-up audit, proposed only:** LaterG40.8–42.3s target-rate activity
occurs outside rimgeometry: classifier73.479–99.819mm vs12mmband, no rimmodetoggle,
smallgainsteps. Wideningrimband to cover it would mislabelgeometry. I43 already
rejected globaltotaltiltshaping; do not rebrand a scalarretune as a newmethod.
A separate limited controlnormal sharedbydesiredattitude/staticFF is a possible
futurecausalprobe, with observer/preview retained and explicit lag risk; not
implemented/tested. Correctpoint/family doesnot proveintrinsicnormal istrueslope.

**Evidence:** [I96 reports, PDF, video and exact source](docs/iterations/2026-11-28/gain-branch-consistency/README.md).
Independentcomparison andfinalmedia/curationreceipts accompany the closedrecord;
source/test scopesandtiming/accessorcorrections above remain visible.

### I-96 verification/media closure — 2026-11-28

Independent frozen reduction agrees on all341 comparisons across both arms,
fixedwindow maxima/RMS/peaktimes, strictscreens, firstdifferences andnestedgaincounts.
Bothvalidcaptures3500substeps/700completeholds/0failedholds. Theseareverification
ofthesametwo episodes, notadditionalphysicaltrials. Final17runner/featurecontracts
plus4separatearithmeticcontracts aresubsets, not fullsuite oroverlapaddition.
Fixedfilmsdecode121/121eventframes and201/201goalframes at1×, rawmodel4bodies/
111geometries, sixencodedstillsreviewed, terminal133sUNHELD. EventSHA
`4b6981a014e666b80830cb6d5b32f4a8e74e89f0338448d0117fb1f471f0fed2`,
goalSHA `6bb425d16cf0cfcf0ca2869e64b212ec32a9609cf52e535ca0589673600983af`.
Selectionsunchangedafteroutcomes; separateinputpathreceiptbindsvalidN+retryS.
FindingsPDFstage01 preserved, stage02onlyimprovesresult-firstwording/spacing.
No morephysics/defaultchange orclaimbothuserissuesaresolved.

### I-97 — 2026-11-29 / proposed, existing-record clarification only

**Question:** User suspects low speed/insufficient torque at the gap, and slope/
belt motion in the straight151→69mm comparison. Separate insufficient requested
escape effort, approach momentum and physical actuator capacity. No newphysics,
raw-array reduction, controller implementation, parameters or acceptedfix.

**Existing evidence:** Native eight+.9,35.4s desires21.48mm/s but barelymoves;
appliedshaft/shelltorques[.03128,.05824,.21914]Nm below[1.5,.6,.6]. No clipping
in native45sprefix. Two loadedrims andinactivebeltcommands. I94/I95earlierescape
usesunchangedcaps butregresseslater. Same-statecap-onlyincrease withfixeddesign
wouldnotchangecurrentcommand; strongerusefuleffort remainsplausible, notproven.

**Proposed discriminator:** Separate smoothboundedadditionaljoint-rate tracking
torque duringobservabletwo-rimstall, preservingposture/observer/hold/gains/path/
caps. Freeze direction/amplitude/ramp/duration/safety/pairedcriteria before any
trial. Measureusefultravelvsbodyrotation/slip/loadtransfer. Do not simultaneously
raiseapproachspeed orcaps. This isnot implemented orrun.

**Straight qualification:** Existing20.430–20.585referencecluster precedes first
recordedbeltBpressure~20.615 inthistransfer; laterpressure andprecedingbeltcommands
overlap. Provenupstreamreferencecontributiondoesnotexcludelaterbelt/terrainroles.
Lastsolve5mspressuresarenotall1msforces orcausalshares. No belt-only or slope-only
cause established; baselineandI95/I96rejectionsunchanged.

**Evidence:** [I97 proposed diagnostic and sourced clarification](docs/iterations/2026-11-29/gap-drive-strength/README.md).

### I-97 implementation authorized — 2026-11-29 / design approved, prephysics work

Userrequestsproceedwithsmoothboundedextraescape onexistingcaps. Approveinitial
10%torquebudgets[.15,.06,.06]Nm times tanh(jointrateerror/.20rad/s), .5srise,
1sactivity,.5sreturn, onestallattempt/reset. SameobservableGstallconditions/.25s
dwell; nativeposturetarget/gains/observer/estimatorhold/nominalreferences unchanged.
Extraonlypre-sync threejointtorques; nativecommandheadroompriority, saturation/
unsafe/release/recovered/reversal return. Slew/boxconflicts explicitlylogged;
no totalcommandslew/passivity/stabilityclaim. Fixedconservativeprobe, not newcaps,
notpost-outcometuning. Exactsource/contracts/settingsfreezebeforephysics.

Original I91eight+.9/yaw158,45sprefix133s Gazebo/DART nativeB060,5/1ms; freshN
all79prefixexceptterminalheld. Capture27.5–42.5s. RetainI95Gbenefit/safetycriteria
andlater45sfollowup. Broader/fullrouteconditionalonlyafterbenefit/nonregression.
No newoutcomeclaimed. [I97 settings andscope](docs/iterations/2026-11-29/gap-drive-strength/README.md).

### I-98 — 2026-11-29 / read-only sideways-command audit preparing

**Question:** Userasksifbelt/shellcommandedsideways inI95straightdeparture.
Do notassureotherwisewithoutreconstruction. Bodyvrefalignedwithpathdoesnot
excludeindividualdrivecrosscomponents orbalancefeedback. Theirintendedsum,
actualtracking, saturation andcontactforcesdiffer.

**Design:** ExistingI95straight−1 N/R45s/yaw113B060 plusI91Nparity; fixed20–24s,
clusterholds[20.430,20.590), transfer[20.590,21.000), snapshots20.8/22.4.
Reconstructknowngeometry/inferredJacobians; projectrequested/actualdrivemotion
crosspath, bodyrotation andpreviousheldbelts separately. KeepLQRreference/state
termsactualunits; torquesarenotkinematicrates. Integrateallretained1mscontact
lateralimpulsesbyfamily, admitted/rejectedseparate, zeroN/nonzeroFt preserved,
positive/negative/net toavoidcancellation. No physicalnewtrial orcausal-share
claim. Registerexactsource/windows/inputs beforearrayreductions, preservecompact
evidence. [I98 scope](docs/iterations/2026-11-29/sideways-command-audit/README.md).

### I-97 completed — 2026-11-29 / analyzed, insufficient benefit

TwoactualGazebo/DART45s9001state episodes exit0/nophysicalfailure. FreshNall79
I91prefixexact exceptdeclaredterminalheldshortening. Twoattempts/tworecordings,
noretry. Frozenprotocol112sources/92inputs SHA
`16315c9a998b3387c5017d2fa5a6c8e64f20208e08cec56841f4a918ff83957c`;
campaignseal1322files SHA
`d74474814011da2c3a1688d40444226bee6d110f3661528cc0c17101c8e40c93`.
Nativecore/defaults/limitsunchanged; Eonlydeclaredtorquehelper ledger.

**Outcome:** Stall10.285→10.205s, localtimedpeak227.313→226.191mm fail unchanged
benefitlimits5s/159.119mm. All9otherpairedchecks pass. Wholepathpeak95.380→93.117mm,
accel2.214→2.143m/s², tilt8.377°andω.581rad/s unchanged; clipping0both,
45timed6.759→6.806mm. GenericSTOP_FEATURE_INITIAL_REGRESSION here means
insufficientbenefit, notfailedsafety. Nofull133goal/settlingtest oradoption.

**Actual application:** E399rows28.345–30.335, firststate28.350; trigger28.340,
timeoutreturn29.840, done30.340. Peakextra[.119057,.012782,.011691]Nm. Noheadroom
suppression, slewoverride ortrackingopposition. Capsdidnotremovehelper.

**Posthoc mechanism:** Separatelyregistered29/30s snapshots show at29s shaft
extra+.11837 vsE-native-minus-N−.12506Nm, netapplied−.00669; attitudecomponent
change−.12244. At30extra+.09637/nativechange−.10479/net−.00841. Translation
negligible; bothrimsremainloaded. Dependentclosedlooptermdifferences demonstratethe
counteraction, notforce-causepercentages. Rejectthisfixedconservativepulse,
notallstronger/longercommands/fasterapproach. Noamplitudesearch/broaderlaunch.
Coordinatingloadtransferwithbalancetarget remainsdifferentfromaddingtorqueon top.

**Checks:** Independent460scalars/31booleans/all11gatedecisionsagree, max2.22e−16.
Bothcaptures15000substeps/3000completeholds/0failedholds. Finalscopes20feature,
6runner,4primary,2independentclosurecontracts; overlappingearlierstagesnotadded,
notfullsuite. Initialtest-onlydecimal-equalityfixturefailurepreserved/corrected
beforephysics. Sourcefixedafterfreeze. Movie451decodedframes22.55s/full45at2×,
4bodies/111geoms, exactposeclocks, terminal45UNHELD, explicit45/133prefix.
Mediafull-selectiondeclaredbeforephysics; actualsourcefreezeafterNlaunch but
beforeoutcomereads/Elaunch, accuratelyqualified. SHA
`8c5a9a84c176dcffa36e8df71c036737963f65d0411ecbed478b86eaa8286915`.
PDFstages1/2preserved; stage3addsregisteredposthoccounteractionwithoutmetricchange.
[Result, PDF/video and exactsources](docs/iterations/2026-11-29/gap-drive-strength/README.md).

### I-98 completed — 2026-11-29 / existing-log audit, no new physics

**Evidence:** I95straight−1 N/R original45s/yaw113B060, fixed20–24s each801control
states/4000existing1mssolves. Nall79I91exact. Inferredlocatorloads/rawrollingrefs
reproduceexactly; LQRdecompositionmax1.8e−15. Kinematiccalls only; no forward,
physics/controller/observerrerun. Threefocused sign/forcearithmeticcontracts pass;
initialstrictfloat-equalityfixture correctedwith1e−14tolbeforearrays, bothstages
preserved. No case/tuning/adoption counts added.

**Observed:** Desiredbodycross≈0. At20.585 shaft/shellBtargets compatiblecross
+.874579/−.874579m/s, refs+26.0559/−91.8959rad/s vsactual+2.1117/−2.5227.
Newclippedtorques+1.5/−.6Nm actafterstate. Netdesiredcancellationdoesnotguarantee
actualcancellation. Actualcross+.023773m/s atthatmomentis towardpath, so do not
callit aninstantaneousnetoutwardinstruction. Earlyclusterholds20.430–20.590
nonzeroadmittedforceshellBonly. Latertransfer20.590–21.000beltBhas134nonzero
forcerowswithnonzeroheldspeed; compatiblebeltrootcrossminimum−.589507m/s toward
departure. Samplednetbeltcrossforce×dt−.997301Ns (positive+.213223/negative−1.210525),
shellB+.735146. Beltnormal/tangentialparts−.364262/−.633039Ns; notallmotorforce.
25zeroN/nonzeroFt admittedbeltrows contribute−.198935Ns and remainretained.
Rejectedrowsseparate; simulatorrecordsnotvalidatedhardware or exactsolverimpulses.

At20.800lastsolvebeltforcezero, shellBnonzero. Measuredcross−17.339mm/s compares
joint+3.043/bodyrotation−20.410mm/s compatiblemotion. Oneframecan'trepresentall
nearbycontactholds. Existing20.685example loadedbeltB18.062N; emittedbelt.3082m/s
=.2881LQR+.0201rollingFF, with0sync/fade. MostLQRtermcomesfromorientation/rate,
notproofwrongpreview/misassignment. Rnetbelttransferforceintegral−1.701086Ns
plusopposingshell+1.489384 despite smallerdeparture—noforcepercentageallocation.

**Decision:** Noassurancethatmotorsavoidsidewaysaction. Individuallateralandbalance
commandsarepresent; laterbeltforcescanactoutward. Referencespikecausalcontribution
isretained; belt/terrainsharesnotisolated. Nofinalcauseclaim,no defaultchange.
Compact21artifacthashes/sourcearchive11membersverified, sevenevidencelinkschecked.
[Completed signedcommand/forceaudit](docs/iterations/2026-11-29/sideways-command-audit/README.md).

### I-99 — 2026-11-29 / approved design, implementation and prephysics checks

**Question:** G'sposturetransferescapesearlier; E'sadditivetorqueiscounteredby
balance. CancoordinatingnormalusedbyattitudetargetandholdingFF retainescape
withoutlaterjerks? ReuseEXACTI95Gsource/settings, rawtriggers/estimatorhold.
OnfirstGshift initialize separatecontrolnormalraw; normalizedfirstorder.2s
onceper5ms throughreset. OnlybaseattitudeandstaticsupportFFusecontrolnormal;
rolling/locator/rawestimator/gainphase/verticalvref/previewremainnative. NoEdrive
pulse/noSgainrestriction/newωref. Logallraw/control/base/G/usedtargets+torques,
Gprojectiondifferences, actualerror/commandledger; lagisexplicitnotbetterestimate.

**Conditions:** OriginalGazebo/DART I91eight+.9/yaw158B060 nativegains/.60operating
belts/[1.5,.6,.6]Nm,5/1ms. BEFOREfreeze/physicsamendinitial3×45sproposal:
N/Hfull133swithgoalhold, G45exactI95G79fields. FreshNall79fullI91required.
Capture27.5–42.5. Initialgatesonlycommon0–45 analysisprefix(lastheldfalseinview,
rawneveredited); fullN/HstrictI91separate. Latepeaksdonotrelaxprefixsafety.

**Criteria:** I95Gbenefitandallnon-tiltpairedrulesunchanged. I99onlyabsolute
platformtilt<=15deg replacesmin(12,N+2), sincepostrimnativecanrequest11.052deg,
Gtargetcap14+1margin. Newprospectivestudycriterionnotmotor/stabilityrating.
AlsoevaluateoldI95gatevectorUNCHANGED; nevereraseGold5failures oradoptretroactively.
Prefixpassnotfullroutearrival/rotationacceptance. Nophysicaloutcomeclaimed.
[I99 declared design](docs/iterations/2026-11-29/coordinated-gap-recovery/README.md).

### I-100 — 2026-11-29 / approved time-gated belt-feedback causal probe

**Question:** Doeslaterbelt-BLQRfeedbackamplifythestraightdepartureorprovide
neededbalance? N/Zfull45soriginalstraight−1/yaw113B060, capture20–24s.
Onlycontrolindices4118≤i<4200 ([20.590,21.000)) adddeltaB=negativeofnativebeltB
LQRcomponentpre-sync. RawLQRfielduntouched; jointtorques/ref/K/error/observer/
normal/FF/support/preview/fade/clippingretainnativerules. Strictnativeinputs+
declareddeltaledger; nativepreparationmayreplacepartofremovedcommand,logactual
effect. Source/settings/evalfreeze/contractsbeforephysics. FreshNall79I91.

Reportpairedwindows/full45,I91path/balance/goal/fullrotationchecks, immediate
maskandrestorationsteps. Descriptivecausalprobe, nottime-triggereddeployablefix,
no actuatorforce-causepercentages; balanceworseningcannotcountassolution.
Configuration-basedsuccessorconditionalonseparaterootreview, noautoexpansion.
[I100 declared scope](docs/iterations/2026-11-29/belt-feedback-transfer/README.md).

### I-99 prephysics attitude-scoring qualification — 2026-11-29

BeforeI99physics/sourcefreeze, rootandindependentreviewseparatelyidentifythat
coreI91nativeuperrorusesrecordedreferencequat. Hrecordedquat isconditioned+G,
so fullI91scoremustbecalledUSED-target. AlsoevaluateRAW-CURRENT-NATIVEtarget
atHsamephysicalstate viaanalysis-onlycopy/metricview, retainingalloriginalI91
thresholds. Reportbothstrictvectors/goalholds plusraw/savedNerrors. No rawrecord
mutation orclaimoriginalnativepasssolelyfrommovedtarget. Thisqualifiesfixed
metricsbeforeoutcomes, notoutcome-basedthresholdtuning. Existingprefixgatesand
newabsolute15studycriterion unchanged. No physicalresultclaimed.

### I-101 — 2026-11-29 / rejected equivalent-scope proposal, no physical trial

Rootproposescommand-onlyRattenuationtoavoidreference/cache/nominalmutation.
Twoindependentregisteredsource/oldRauditsrefutethiscauseinthesavedcase: all9001
rowsinferredtouching/fade1,0modified-helddropouts;44modifiedrefrows20.430–20.815.
Rolling-shaftangleoverwrite/shellanglezero makenominalintegrationunused;
previewreadsmeasuredq/v/records/plane. Commandrewritealgebraicallyequivalent,
max1.19e−14arithmeticdifference;8959rowsbyteidentical. Do notcitearithmetic-induced
contacttrajectorychangesasfixedeffect. No implementation/physics ornewcasecount.
[Negative proposal and evidence](docs/iterations/2026-11-29/reference-scope-audit/README.md).

### I-102 — 2026-11-29 / approved materially different fallback, merit audit first

I100onlymodestlyreducesdeparture. I95Rreturnsnativealpha1whenno scalar fits
currentpre-syncbox. KeepRfeasibleinterval/recovery20sbehavior EXACTheld,
changeonlyinfeasiblebranch toargmin_alpha∈[0,1] max_i abs(base_i+alpha*dir_i)/cap_i;
tielargestalpha. Enumerate10signedlineenvelopeendpoints/intersections, numerical
tiesexplicit. Native1includedensuresworstinstantnormalizedpeaknotworsewithin
roundoff. Markstillinfeasiblewhenpeak>1, finalclipnecessary. Constraintpriority
mayoverriderate-recoveryceiling,log. RetainactualRreference/cachesemantics;
notfalseI101scopefix,noZcombination/newgain/effortweights/parametergrid.

RegistersavedRmeritbeforearrays;independentLPcheck/purecontracts beforefreeze.
Ifmaterialdifference, proposedfreshN/R/Mfull45straight−1/yaw113B060,originalcaps/
design/gains5/1ms;Nall79I91,Rall79I95RrequiredbeforeM. Capture20–33s13k1mssolves
coversupstreamburst+32.12sjerk. OriginalI95Rbenefit/nonregressiongatesunchanged,
fullI91goal/rotationcriteriaseparate. NoI102physicalGOyet, I99N/G/Hserialpriority.
[I102 prospective design](docs/iterations/2026-11-29/minimum-violation-reference/README.md).

### I-100 completed — 2026-11-29 / modest causal influence, not a fix

Two45s9001stateGazebo/DARTepisodes exit0/nophysicalfailure;Nall79I91exact,
all79upstreamthrough20.585exact. Protocol111sources/92inputs SHA
`1985a0ca10d177a2a2e32bde549322b982a4deae179b9517832705fc88cf3736`;
campaignseal1320 SHA
`81ccd8f24b572cee58cc916b91fbebdc40a4bb7045369dcfe77d1c5e7ad230e8`.
Firstmask/input20.605→state20.610;48nonzerorows20.605–20.910outof82active,
maxBfeedbackremoved.535957m/s, allsurvivepreview. At21rawLQR_Balready0;
no directmaskrestorationstep. Upstreamreferenceburst retained.

Event20–24pathpeak151.014→143.847mm, timed154.750→147.478,50msaccel4.212→3.578.
Wholeaccel4.613→4.762m/s² peaks30.105vs29.890farafterwindow;ω1.480→1.493rad/s.
Final2s goalmax10.619→12.058mm, XY46.562→13.793mm/s, totalω.29609→.09379rad/s.
Zpassespathpeakandfinalposition/speed/balancewhichNfails,butstillfullrotation
fails. Nonstrictclockpolicyadoption; effectreal/modest, notentiredeparturecause.

Independent471comparisons(436scalars/32booleans/3other) agree,max4.44e−16.
Both4000solves/800holds checked. Final20feature/runner/primary+4separateindependent
contracts scopednotfullsuite. Firsttestinvocationwrongfilenamesran0; corrected
beforephysicsandpreserved. Mediaall451full2×+81event1×framesdecode, exactposes/
clocks4body111geom, goalholdpresent/45UNHELD. MediaregbeforeNlaunch; prior
syntaxfixpreservedbeforefreeze. No defaultchange/broaderlaunch.
[I100 complete record](docs/iterations/2026-11-29/belt-feedback-transfer/README.md).

### I-99 completed — 2026-11-29 / moving-route benefit, goal failure

N133/G45/H133 GazeboClassic/DART episodes allcomplete,exit0/nofall. Nall79
originalI91andGall79I95Gexact. Finalprotocolstage02SHA
`e3d2991fd5e9e71c50e666a295aba12d2d158211348daa3560bc520211a6df73`;
1990fileseal`0cd44a6eafe12b9e76611781cf2167f42cc8269a4ac2e0c240026fe9dbc96df5`.
ExactGcomposedwith.2scontrolnormalforattitudeandholdingFFonly;rawwrench/normal/
geometry/gains/rolling/previewuntouched. Defaults/capsunchanged, onlinecontacts
inferred. Bodyexactsimstate. Prefix0–45stallN/G/H10.285/2.815/2.865s,
localtimed227.31/83.44/87.15mm,accel2.214/5.655/3.478m/s²,
ω.581/1.093/.795rad/s,tilt8.377/11.391/11.374deg,clip0/.310/0s.
Hstillfails45error/accel/angularpairedprefixchecks,plusoriginalI95tiltcriterion.
Prospectivenew15degruleneverrewritesGoldfivefails.

FullHpassesalloriginalI91moving/practicalchecks,BOTHUSEDandRAW-CURRENT-NATIVE
attitudetargetviews: pathpeak228.55→146.19mm,timedpeak297.67→153.11mm,
timedRMS63.08→50.55mm,ω4.243→1.671rad/s,speed.643→.442m/s.
GeoRMS32.76→38.43mm,accel6.971→7.454m/s² andabsworldZrotation12.61→21.81rad
worsen. Final2sHgoal45.73mm/XY.25223m/s/ω1.57755rad/s failposition/speed/balance
androtation,whileNfinalholdpasses. Neitherfullscreenpasses; Hnotadopted.
RawHuppeak8.426/RMS1.271degvsused4.082/.716,sofilterlagisnotconcealed.

PrimarySHA`5ed44ee9002dc2ebc43be50c450ed7978033e2a4a21340c28c39b077c1abbf5e`.
Independent1109scalars/185booleans/eightgatevectorsagree,max3.55e−15; fullrecovery
metadataschemanotincoverage.23feature/runner/primarycontractsand3environment
preflights separatefromindependentcontracts. Full1331/gap361videoframesdecode,
exactpose/sharedclock/heldsemanticschecked. Posthocgoalregisteredbeforeown
reductions: Goffsetzero123–133,filteractiveall2001rows,sepmax2.211deg; at123
sep.001296degbodωalready.4983. Persistentfiltertestablelatercontribution,
notproveninitialspincause. [Completed I99 record](docs/iterations/2026-11-29/coordinated-gap-recovery/README.md).

### I-102 completed — 2026-11-29 / instantaneous minimax improves demand, not path

SavedRmerit19infeasiblerows/18materialαchanges,no-worsenormalizedpeak,
independentLPagreement<=2.22e−16;worstnative15.019→minimax2.229stillnotfeasible.
32syntheticLPcasesmax4.44e−16. Finalfeaturestage02fixesonlydiagnosticboolbefore
physics, noalpha/commandchange;stage01preserved.29combinedfeature/runner/primary
contracts+3environmentpreflightsseparatefromLPchecks. ProtocolSHA
`ae8edd9bf310ffda85a0a98d2fce24ddddb5246e84f928569ef1c7de4646ecb3`.

N/R/Mall45s9001states,exit0/nofall,N79I91/R79I95Rexact.1992filesealSHA
`cb267bd2482633900fad391b93a00212a49df2dfb3d972cd37570f5552962820`;
primary`628d5e11f8373f08df362d52d8f2c27a452118dde39a65881071cc9191c3a569`.
N/R/Mpathpeak151.014/68.622/142.805mm,accel4.613/6.740/4.704m/s²,
ω1.480/1.575/1.129rad/s,clip.145/.095/.030s. MfixesRpairedaccelregression
butfailsunchangedpathbenefit142.8>75.51mmandtailω.34222>.330998rad/s.
FinalXYM48.064mm/svsR.108/N46.562;Mstillfailsstrictposition+rotation.
FirstR→Mcommand20.435→state20.440; later32.12differenceishistory-mediated,
notisolatedsame-statecommand. SixMtrajectoryinfeasiblerowsremain.
RejectM,noautoexpansion/defaultchange. Independentverification/mediaawaitclosure.
[I102 record](docs/iterations/2026-11-29/minimum-violation-reference/README.md).

### I-103 — 2026-11-29 / approved goal-mode release, no physical result yet

I99Hpassesfulloriginalmovingchecksbutnotgoal; testreleasingadditionalcontrol
normalfilteratstoppedreference. ComposeexactfrozenH. Afterfirstactivation,
plannedXYspeed<=.005m/s ANDacceleration<=1e−12m/s² ANDGnonshiftfor.25selapsed
intervals, rampτ.2→0quinticover.5s; thenexactrawnormal,inactiveuntilcontroller
reset. Retainseparategoalhistoryacrossinternalfilterreset. OnlyHtwoattitude/
holdingFFconsumers change. Noheading/yawhelper/newωref/gains/caps/sensors.
Tausmoothnessisnottotalcommand/reference/safetybound. Lowvelocity-onlyqualifies
114.320duringmotion; zeroaccelerationfirst123. Source/contractsfreezebeforeGO.

OnefreshJfull133 eight+.9/yaw158,B060nativegainsGazebo/DART5/1ms,exactsimbody,
inferredcontacts,122–133diagnosticcapture. ReusejustsealedI99N/Hboundbyhashes,
notnewphysicalepisodes. Requireall79exactHbeforefirstchangedcommand;recorded
physical/observer/previousinputexactthroughthatpre-actuationrow. FullI91used/
rawcurrentnativeviews/goal/fullωunchanged. Hprefixfailuresretainedbyconstruction,
noretroacceptance. FixedN/H/J120–1331×movieincludesactualgoal123–133/133UNHELD.
Goalfilterlagtestdoesnotassertinitialspincause;noguaranteeoffix/adoption.
[I103 declared design](docs/iterations/2026-11-29/goal-balance-release/README.md).

### I-103 prephysics closure — 2026-11-29 / one J authorized

ExactH/Gdependencyhashesverified. Eightfinalfeaturecontractspass;twoearlier
overlapping7pass/1test-expressionroundofffailurespreserved,policyunchanged.
Combined15unique(8feature/5runner/2primary),Jenvironmentpreflight0;independent
threecontracts/source separatelyregistered.116source/106inputprotocolSHA
`9b93bac6b64c09f2da6af83a17244831414910ea120dedf75d98df4ddffee188`.
Rootreadfeature/primary/criteria/receipt,authorizesONEdetachedJ133afterI102sealed.
Nootherphysicsactive,noautomaticretry/retune. Formalclose/sealbeforeoutcomes.

### I-104 — 2026-11-29 / conditional goal-braking proposal, no implementation

BeforeI103outcomeread, consideronlyifJstillfailstheuser'srequiredgoalsettling:
existingboundedreaction-shellheadinghelper ONLYafterplannedstopdwell, latch
currentheadingatgoal, .5ssmoothentry, oldfixedP.2/D.06/motor.15Nm/horizontal
reactionbudget.05Nm andnativeunloaded-shell/minlevereligibility. Noheading
changealongpath; fullI91used/raw/rotationlimitsunchanged. ProposedJ+brake
comparisonmustmatchmoving79prefix, noforce/sensortruthonline. Firstassess
sealedHgoaleligiblelever/free-shellcoverage,notaforecastorstabilityproof.
Noimplementation/physicsGOorresultyet;I103mayobviatethisproposal.

### I-103 completed — 2026-11-29 / release alone worsens stopping

OneJ133/26601Gazebo/DART,exit0/nofall;sealed666filesSHA
`9ba1192fc574e1286282e0d81d6cacc7d19d8aa2898f81762941a0235aaf4795`.
All79H/Jexactbeforefirstcommand/reference123.255,physical/observer/priorinput
throughthatpre-actuationstateexact;firstphysicalchange123.260. Release123.25–
123.75,1851native-goalrows. No earliermovingchange, no claimedprefixrepair.
Final2sH/Jgoalmax45.726/103.588mm,XY.252230/.369763m/s,ω1.577555/2.158747rad/s,
usedup2.113/2.977deg. Finalsamplegoal45.726→102.794mm. BothUSED/RAWfullscreens
stillfailonlyposition/speed/balanceandfullrotation. Path146.186/timed153.108mm
andaccel7.454m/s²exactH. RejectJ;notestimatorlagfix/notdefaultadoption.

PrimarySHA`7d4c3fe7f5ed173af80674a82bd185ba54d0fca212f670e78d43073e19000ae5`.
Independent886scalars/174booleans/sixgatevectorsagree,max3.55e−15,all79boundary
agrees;recurrence0/support3.89e−16. Recoverymetadataoutsidecoverage. All261
goalframesdecode, N/Hreuseddeclared,133UNHELD;videoSHA
`1c7d1700cb52430f2bb09e17e2b17a84675870a973034a48f634264e9138a753`.
[Complete I103 record](docs/iterations/2026-11-29/goal-balance-release/README.md).

### I-104 implementation amendment — 2026-11-29 / H plus goal brake

RegisteredbeforeJoutcome, Hgoalgeometryaudit1951/1951rowsnativefree-shell/
levereligible,|axisz|.880–.999,directyawcapacity.0926–.1498Nm vsD-only
need.0209–.0850Nm. Notnetclosedloopauthority/headroom/stabilityprediction,
shellspeeds5.98/5.45rad/s,nospeed/momentumgovernororindefiniteholdclaim.
AfterJnegativeoutcomeandBEFOREKphysics amendbasefromproposedJtoexactH,
retainingits.2scontrolnormal. IndependentstopstateusesHactivation+samev/a/G
.25dwell,latchCURRENTgoalheading,quintic.5entry,P.2/D.06worldzref0,
Perrorcap.5rad,motor.15Nm/rollreaction.05Nm,minlever.12/inferredshell<=5%.
Nonativedefault/latch/gain/cap/observer/contact/refchange. Explicitheaded
ledgerbeforefade/clip;nomovinghelper. Extendresult-ownedI76/I91guardsopenly,
originalfree_heading=falseexpected;separateverifiedgoalpolicyintegrity,
all12PERFORMANCEthresholdsunchangedUSED/RAW. All Hprefixfailuresremain.
OneK133planned,capture122–133,reuseN/H/Jnotnewepisodes,all79Hbeforeeffect/
physicalthroughcommandboundaryrequired. ImplementationonlyGO,NOTphysicsyet.
[I104 declared scope](docs/iterations/2026-11-29/goal-heading-brake/README.md).

### I-99–I-103 evidence closure — 2026-11-29

Allcompactfiles/source/raw/reviewarchivememberhashesverified. Compactartifact
counts/bytes:I99 113/9,941,807;I100 91/7,147,657;I101 9/43,748;
I102 137/11,267,924;I103 87/6,839,204. Exactsource264/140/7/164/150members;
fullraw2550/1746/8/2795/989members,respectively. ReadingZIPsareseparatefrom
fullreproductionarchives; densearrays/videosremainlocal,compactevidence/git
sourcearchivesretained. I101addszerophysicalepisodes. CombinedgapPDF6pages
`df240c3b1de16b6424cd77d3172bfcd3647fede15166e5b5d313c8b1f7337362`;
straightPDF4pages`9877af526a3355013ddb6eb132bbe73a8284b086d7d56dd462a1dc99e87c268b`.

I102independent864comparisonsagree,max8.88e−16; all3×13000solves/2600holds
checked,sixLPfallbackobjectiveszeroerror. Fallbackmetadata.primaryscales[1,1]
meansoverallendpointfractions,notfallbackrange; actualsixMfallbacksα0 at
20.435/.440/.580/.585/.590/.595,allstillinfeasible. Frozensource/reportnotedited.
Firstfullrenderexternallyinterruptedframe200exit252,exactretryretained.
EncodedQAthenfindscloned+.9radcaptiononactualstraight−1case. Preservethewrong
captionrenders, correctONLYheader/newsource/cutsunchanged. Intermediateregister
stale-before-arrayclaimcorrectedexplicitstage03,previousrecordretained.
Finalfull451/event261decodeSHA
`6cddc426b70f9368117ea2f4ea3c4bf479c0898e3aca3740030354a2e207be91`/
`53ea30b751df1558712d2db24ea48e2203fbef4ceada32dad7f1b601f3558022`.
No physicaldata, metric or scientificoutcome changesfromdisplay/setupcorrections.
See[datedindex](docs/iterations/2026-11-29/README.md)and[reproductioncommands](docs/iterations/2026-11-29/REPRODUCE.md).

### I-104 prephysics closure — 2026-11-29 / one K authorized

Tenfinalfeaturecontracts+7runner+3primary=20uniquecombined,notfullsuite.
Earlier9pass/1syntheticfixturefailurepreserved;correctedpre-goalaxisallowsG
activation,policyparametersunchanged. Conservativepositiveinferredloadguard
declared;actualgoalheadingerroronlywhenramp>0,nativeinitiallatchunchanged.
Fiveindependentcontracts/separatebefore-Kpreregistration;exactsource117/input113
protocolSHA`fa492ffc76ed1f1499321f281e78f644d56427f7e852aa5b3103ab2f2b7262aa`.
Physics-envpreflight0. Rootreviewsfeature,parentminimaldiff,all79strongparity,
explicitnativefree_headingfalse/separatevalidityandunchanged12performancelimits.
OneK133detachedauthorized,solephysicsjob. Noautomaticretry/retune/broaderlaunch.

### I-104 stage01 setup failure — 2026-11-29 / zero physical steps

Firstauthorizedlaunch exits1 beforeworkspace/plantcreation: copiedparent
module-relativeBASE resolvesnewresultroot/runtime/route.py (missing) during
registered_cases/preflight. Counts={},feature_rows empty,noprecision/rollout/
substeps/outcome. Thisisnotascientifictrajectoryorcontrollerfailure.
Keepfa492ffcstage01exactsource/protocol/exittraceandempty-datareceipts.
Rootauthorizespath-onlyrepairparent.BASE=originalreference,realparentpreflight
contractandpreflight-onlycoverage,thennewstage02freeze/receiptbeforeretryGO.
No changedpolicy/gains/caps, no silent retry, no addedphysicalcasecount.

### I-104 corrected launch — 2026-11-29 / stage02, policy unchanged

Seal132failedsetupfilesSHA
`3c2a64f96094e220c4168cdfb89306607d452c32d80b73ce32c32c32350927b3`.
BindcanonicalI76parent.BASEfromsamehelperinruntimeandpreflight;newcontract
executesactualparent.preflight/18caseregistry. Final21unique(10feature/8runner/
3primary)overlapearlier20,dontsum. Envpreflight0. Controllerfeature/math/
parameters/parentguard/evaluatorunchanged;newprotocol117sources/113inputsSHA
`678142e5d6c0cdaa0019dce4c66d2ac7b9cc2730ff731bfe3260ea770a5b84e3`.
Rootreviewspathcorrection+actualpreflightandissuesonefreshK133retryGO,
campaign_stage02/eight_p090_K,solephysicsjob. BeforevalidKphysics/outcomes,
selectionstage03addsfixedN/Kfull0–1332×1331frames,togetherwithoriginalH/J/K
goal261frames. SelectionSHA
`b85402b5f6cb108a768397ea5c13cf49659f15e919ef4d900b464469ebffcff3`.
Subsequentdisplayimplementationregistrationsarehonestduringrecording/pre-own-
arrays; source-gridwording100msfull/50msgoalcorrectionpreserved,selections
unchanged. Independentfree-shell-pressurediagnosticregistersbeforeownreads,
evaluation-only/no gatechange. Nooverwritingzero-stepattemptorautoretuning.

### I-104 completed physical trial — 2026-11-29 / partial rotation benefit, no stop

Correctedstage02K133/26601exit0/nofall;sealed667filesSHA
`4a60bb053a12cb2d31fc1a867ec1547c4a27c51d38db496949079f4abe1fa43f`.
All79H/Kbeforefirstheading/request/applied123.255exact;physical/observer/prior
inputthroughthatrowexact,firststate123.260. Onephysicalepisode/twoprocess
attempts (first0steps). Trace11000solves/2200holds/0failed. PrimarySHA
`58e82ef6765fb46d7e2d7d9b36a1e3c3fd0a20148f1689d4ce202417e62e8967`.
Declaredgoalpolicyvalidtruebothviews, actualnativefree_heading=false/original
nativeonlyINVALID_EVIDENCEretained. Same12performancethresholds,nogaterelaxation.
H/KtailωRMS.914/.495rad/s,peak1.578/1.390improve;XY.25223/.29797m/s and
goal45.726/47.821mmworsen. Instantterminalω~.584rad/snotsettled. Bothviews
stillfailposition/speed/balanceandfullrotationonly. Path146.186/timed153.108mm/
fullaccel7.454exactH. No adoption/defaultchange. All1592full/goalframesdecode,
fullN/Ksha`37ef8f58038be83d464652e0c20f3e07f243b45cfd1091a4b46062da64f0f0b6`,
goalH/J/Ksha`b85f03b5c6caf151309a468dd415af530a01339af0b71cec1c4bf1a4e88c32aa`.
Independentreductioncorrection/closureseparatelyretained,pendingfinalcomparison.

### I-105 — 2026-11-29 / approved reaction-consistency experiment

RegisteredbeforeownKarrays, postrecordingsame-stateauditshowsnativefree-shell
ratefeedbackopposesgoalhelper:A1949/1949activefreerows,B1764/1806. Nativevrefs0,
goalactualratespeaksA10.675/B6.517rad/s. At124measured−5.9856rad/s, ownrate
LQR+.07624Nm/combinedjointblock+.06807/allLQR+.03538/helper−.03670/net−.001322
pershell(noclip). At125allLQR+.05400/helper−.05504;131ApostSync+.05732/−.05805.
Commandidentity,notforce-causepercentageorproofofremovaldampingsafety.
Pressurediagnostic12Bsampledrows.060sheldexposureinferredfreewithactualpositive
lastsolvepressure;stateprecedesnewcommand,notwholeholdoruniquecausalproof.

ExactKbase+onlyprivatefeedbackshellrate reference r_used=r_native+ramp*(dq−r_native)
onsameKgoal-ramp/free/positiveinferredload/minlevereligibility. Fullrampzeroes
freerotorvelocityerroracrossALLLQRrows; bodyfeedbackandbankretained,effective
statefeedbackcolumnsmaskedsooriginalLQRstabilityguaranteecannotbeclaimed.
Outer/rawrefs/nominal/cache/previewinputsuntouched. Nativewrites_held.vrefwhen
touching: restoreonlythatentrytorawargcopyafteractualfeedback; keepload/gain/FF.
On!touchingcacheunchanged. Currentloadselect measurementiftouchingelseheld,
matchingnative; previousbrakelatch/currentgridrampwithoutdoubleupdatesverified
atlaterheadingconsumer. Lograw/private/cache/error/gain/commandclosureexactly.
NoPD/gain-bank/cap/observer/contact/FFchange,shellspeedgovernor,stabilityproof
orhandoverguarantee. Smoothentrynotboundsontotalreaction/dampingrestoration.

OneL133eight+.9/yaw158Gazebo/DARTB060,5/1ms, capture122–133. ReuseK/N/Hnotnew
episodes. All79K/Lpre-effect+physicalthroughfirstappliedproof; unchanged12used/
rawperformancethresholds, truefreeheadingfalse+declaredreactorvalidity. Preserve
alloldprefix/goalnegativeoutcomes. FixedN/Lfull1331+H/K/Lgoal261beforeLreads.
ImplementationGOonly; source/contracts/realparentpreflight/freezebeforeroot
physicalGO. No furthercandidateauthorizedbycompletionalone.
[I105 declared design](docs/iterations/2026-11-29/goal-reaction-consistency/README.md).

### I-104 verification/media closure — 2026-11-29

Independent1174scalars/244booleans/eightgatevectorsagree,max3.55e−15;heading
ledger3.61e−16,all79prefix/physical/11000solve2200hold/cap/reactionchecks pass.
Firstverifieronlyroundoff1.1102e−15>1e−15 fails, source/registration/tracekept.
Correctonlyramptolerance1e−13(torque1e−12/metrics/gates/controller/dataunchanged),
lateverifierstage03/completed_stage02passes,sixuniquefinalcontractsnot5+6.
PDF5pagesSHA`d174d8bffa456179ce20f6aafb6b65a6087c4b3c248bf7ee804bc725c99d76d0`;
independentencoded123.75/133goal+133fullQAagrees. Inactivehelpererror0isOFF
placeholder,notnativeyaw0. Kcurationsource distinguishesintendedstage01zero-
physicsfromexecutedstage02. GoalpressureA1950helperrowsnonepositive;B1807rows
12positive>5%truepressure,.060ssampledexposure132.025–132.625noncontinuous,
max22.303N/helper.075Nm. Statebeforecommand/lastsolveonly,nolive/gatechange,
noguaranteeofloadingthroughhold/uniquecausality. Independent/model/physical
validity remainsseparatefrom2failedgoalperformancechecks.

### I-105 prephysics closure — 2026-11-29 / one L authorized

Sevenfinalfeaturecontracts;earlier5pass/2syntheticfixturefailureskept(fixture
changedheldloadspostfeedback;correctcurrentmeasurement,no policytuning).
18uniquecombined(7feature/8runner/3primary),actualcanonicalparent/envpreflight0.
119source/124inputprotocolSHA
`54004a17d7c8c5f79c9b6320019bb7d58a736ebaf2f01644e198d7c002957b12`.
Rootreviewscurrentloads/held-cache-restoration/privateerror/−Ke/rawrefscope,
sameKgoal/brake/normal/gainbank/caps,andunchanged12performancelimits.
Allowclosedprimary/independentbaselineN/H/J/Kmetricreusewithfixedhashes/windows/
thresholds;Lonlynewlyscored,nonewepisode/analysiscountforreuse. OneL133GO,
solephysicsjob. Noadditionalcandidateorcaseauthorizedbycompletionalone.
FixedN/Lfull1331+H/K/Lgoal261preregistered;finalreadingdelivery5clipsbefore
Loutcomeavoidsduplicatedfullmovieswhileallindividualarchivesretained.

### I-105 completed — 2026-11-29 / one declared case passes and platform settles

L133/26601Gazebo/DARTexit0/nofall,onefreshphysicalepisode/noretries;noactive
physicsafterward.119sources/124inputsunchanged,sealed669filesSHA
`2b15e786848f2a7d4a584d1cbb982fcc88913ee4fd042b91a4d041021f602a6d`.
All79K/Lexactbeforeprivatefeedback/anyfield/applied123.255;physical/observer/
priorinputthroughthatpre-actuationrowexact,firststate123.260.1950changed
private-reference rows(includesfinal133UNHELD),raw/cache/bank/actual−Ke scope
verified;11000solves/2200holds/0failedactualinputs. PrimarySHA
`464d49fde86ea4999139c7cdbcf7741a87206e02e0ba215ea15c37d0f8e2722f`.

ALL12UNCHANGEDperformancelimitspassBOTHUSEDandRAW-CURRENT-NATIVEviews,
declaredgoal/reactionpolicyvalid. Actualnativefree_heading=falseandoriginal
native-onlyINVALID_EVIDENCEpreservedseparately;noclaimunchangednativecontrol.
Position/speed/balancegoodfromplannedgoal123;fullplatformsettlingentry125.09
(2.09afterplannedstop),2sdwellconfirmed127.09,nolaterexitthrough133.
Final2smaxgoal.048664mm,XY.035803mm/s,ω.000871990rad/s(.04996deg/s);
finalsamplegoal.011395mm. Terrain-relativeupmax.000350deg,abstilt7.55675deg,
notworldvertical/hardwareaccuracyevidence. Goal123–133accelpeak.022885m/s²,
speed.009485m/s,zero clipping. No newaggressivegoaltransient.

G/Hmovingbenefitsinherited,notcausedbyL: stall10.285→2.865s,pathpeak228.55→
146.19mm,timed297.67→153.11. MovingRMS32.76→38.43mm/accel6.971→7.454worse
withinoriginalabsoluteperformancegates. OldHpaired0–45failuresremainfailed.
ControlledK/Lsupportscontradictoryfree-rotorobjectiveasagoal-recoverycontributor,
notgeneralcontacttruth/uniquephysicalcause/globalstabilityproof.

Independent1454scalars/302booleans/10gatevectorsagree,max3.55e−15;closedN/H/J/K
metricsreusedONLYafterexactbinding/window/thresholdchecks,Lnewlyaudited.
Fournewarithmeticcontractsseparatefrom18combinedfeature/runner/primary.
Firstverifierassumesnonserializedoptionalinfoflag,fails;source/output/trace
preserved. Correctonlylookup toexportedcandidate-boundaryflagwithcheckedoutcome
scope;directrefs/eligibility/ramp/−Ke/cachearithmeticunchanged. Lateoutcome-aware
stage02/completed_stage02passes,nocontroller/gate/metric/tolerancechange.

ALL1592full/goalframesdecode,exactclock/poses/4bodies111geoms/133UNHELDand
separateencodedframeQA123.75/133goal+133fullpassed. FullSHA
`68cf4f7512eab77cd1148752077b0b0b26cef0b8395677c4cda04a792a9fad52`;
goalSHA`f8c6916d74e83345d4353e041ccc3537e89745bb404350d06a21803c8b96d7e6`.
PDF5pagesSHA`944f5740edbc010797834dd2f47f18f2fb49757c999954b2bf6520a7c09c0826`.
Pressure1950helperrows/shellno sampledpositiveFnor>5%mismatch;lastsolve-only,
notabsenceofalltangentialforce/wholeholdproof. Peakhelperfield0inpressureJSON
meansEMPTYmismatchsubset,nothelperoff. PlatformrestswhilefreeAretainsspin:
goalA/Bpeak14.664/7.339rad/s,end−14.509/−.180,terminalplatformnorm.00022659.
NoallDOFrest/speed/momentumgovernor/indefinitehold/handovervalidation.

### I-105 request-limit qualification and final decision — 2026-11-29

Rootposthocrequestauditregistersbeforeownarrays afterprimaryoutcome. ActualHELD
torquepeaks73.655s: shaft−188.947→−1.5Nm,A238.200→.6,B7.686→.6. LQRdominates,
heading/sync0. Jointrefs−826.309/+2976.011rad/s vsactual+.481/+.162. BeltA
−.886→−.6at73.875. AllPREGOAL,identicalH/K/L;wholeclip.610s,goalclip0.
Actualboundsverified; rawcommandsnotfeasible, nohard-constrainedoptimization
fixclaimed. Wholeacc7.454@66.92/speed.442@73.915/tilt12.468@101.555areinherited
movingpeaks,notnewgoalpenalty. Straightdeparture/otherinitialphasesremainopen.

ROOTREVIEW: retainLascase-specificresearchcandidateafterprimary/independent/
physics/source/mediareview. Thisdeclaredcasepassesapplicationrequirements,
notglobal/defaultpromotion. Originalnativecontroller/config/gain-bankdefaults
unchanged;effectivegoalfeedbacknewlymaskedandnotcoveredbyoldLQRstabilityproof.
No morephysicsinthisbatch. [Complete I105 finding](docs/iterations/2026-11-29/goal-reaction-consistency/README.md).

### I-104/I-105 evidence closure — 2026-11-29

K146compactfiles/11,201,167bytes,283registeredsource members (stage01intended
zero-physics/stage02executed),raw1430verifiedmembers141,356,555bytesSHA
`46673fb641b624dffbe58e45d03d023b7ce4ca112d4b76710727a0789238ef27`;
reviewZIP9,178,199bytesSHA
`5e4d95e6d67dc47475fb97e474baad58b281dcc1aa03bc837870fd07b2dd99ea`.
L145compactfiles/11,892,795bytes,175sourcemembersstage01executed,
raw1180verifiedmembers150,857,353bytesSHA
`a0bc19d48e40fd8ab1df0a1e1a9b7ec5b66583d09181c734bb833430fca22502`;
individualreviewZIP10,629,347bytesSHA
`8ae7a34053711fc6df93ad90d83be19f1868be45ff4f0b4c93ef594759b404dc`.
NineplaintextL/K/Hlearningcopies32,721bytesmatchedtofrozenphysicalsource/input
hashes. InitialcuratorlookupcheckedsourceonlyandmissedLsettings(inputgroup);
partialstagepreserved,correctedstage02checksbothgroups.No controller/datamodify.
Relocatedreadingcopiesnottheoriginalrunnablelayout;fullsourcearchive/reproguide
explainsrestoration. Priorindividualbundlesimmutable;newconsolidatedI99–I105
readingcopywillcarryfinalglobalcontext36andselectedclipswithfullrawseparate.

### I-106 — 2026-11-29 / analyzed saved-data gap-speed hypothesis

Question: user suggests low approach speed causes the stuck gap transition.
Change: read-only reduction of sealed N/I94-R/I95-G/I97-E/I99-H; no new
physical episodes, controller/default changes, tuning or acceptance gates.
Baseline: I91 eight+0.9rad/yaw158deg, same terrain and5ms control/1ms physics;
torque caps1.5/.6/.6N m, belt operating caps.6/.6m/s. Exact registered source
and input hashes are preserved with the compact audit.

All five planned XY path/velocity arrays and20–27.9s approach speed statistics
agree. Native actual34.993mm/s already exceeds desired24.500mm/s at27.9s,
then falls to.785mm/s by28.115s around the two-rim/contact/hold transition.
This does not separate initial impact, friction and controller braking.
At35.4s actual.000120mm/s versus desired21.478; new motor torques use only
2.09/9.71/36.50%of the limits. Both rims correctly inferred; belts inactive;
native45s clipping exposure zero. A higher cap alone leaves this unsaturated
command unchanged. Joint-rate references are not direct motor-speed commands.

Earlier E adds torque only AFTER stall. At29s extra shaft+.11837N m meets
native pre-sync command difference−.12506 (LQR−.125034), net applied difference
−.00669. Its old
10.285→10.205s pause and rejected decision remain. R/G/H shorten pause at
the same approach reference/caps with their old regressions retained. None
tests higher entry momentum. Decision: keep faster coherent approach as an
untested hypothesis; do not conclude a motor-capacity shortfall or claim a fix.
Any later trial must score actual spatial-entry speed, exit and recovery.
Pre-registration print-syntax and reading-metadata setup errors are retained;
neither involved physics. [Report, plot/PDF, exact source, reproduction](docs/iterations/2026-11-29/gap-speed-hypothesis/README.md).

### I-107 — 2026-11-29 / analyzed saved-data belt-speed transition

Question: user suspects loaded belt sideways action and nonsmooth transition
at the straight departure. Change: static model/kinematic and arithmetic
reduction of sealed I95/I98 N/R, I100 Z and I102 M. No physics or live
controller/observer/preview replay. Same straight−1rad/yaw113deg route,
native estimated-contact mode,5ms/1ms and1.5/.6/.6N m,.6/.6m/s caps.
N/R duplicate all79 recorded fields match the previously bound runs.

At20.605s inferred support switches shellB→beltB while actual last solve is
still shellB; new B .002091→.255615m/s. First actual1ms belt force AND
normal>5%weight are20.606s; first5ms sampled pressure row is20.615s, correcting
the older coarse timing description. Actual and inferred surfaces switch
repeatedly; this is not evidence for pure constant computation delay.
At20.925s B0→.560488m/s in5ms while actual/inferred B load18.120/18.357N.
LQR.546193 +rollingFF.014295, syncweight/transitiondelta0. At21s B.578787→0
as support changes to shellB. These large steps are support-dependent LQR
output, not preview blending. Native least_squares does not use the bounded
reference allocator; final total speed has magnitude clipping but no slew cap.
The belt model prescribes surface speed without belt-motor inertia. Command
slew is not robot acceleration.

Loaded B belt-only equivalent translation and actual sampled forces act toward departure
during parts of the event; at20.925 equivalent cross−.54576m/s. Complete root
kinematics also include body rotation and joint motion. State precedes
new input: observed motion at21 cannot be blamed on newly emitted zero speed.
At20.8 one solve has no B force, which cannot exonerate the whole transition.
Retain zero-normal tangential-force rows; integrals are not causal percentages.
The earlier joint-reference spike precedes belt loading, but chronology alone
does not establish the main burst's physical cause. I100's short B-LQR-only
ablation151.014→143.847mm remains a modest branch-specific causal effect.
All-belt speed suppression/full causal separation remains untested. Neither
terrain-only nor belt-only explanation is established. Do not add naive
smoothing as a proven fix; it can retain obsolete speed through a transition.

Stage01 audit omitted Z's additional feedback-mask ledger and failed closure;
source/registration/failure preserved. Stage02 includes bound Z sidecar delta;
same three selected arithmetic contracts pass, overlapping rather than six
tests or the repo suite. Root separately cross-checks selected speeds, command
components and loads against original native NPZs. Its first report-row lookup
missed20.925 in the largest-step list; source/failure retained, corrected
lookup passes with unchanged data/tolerances. Zero new physics throughout.
Decision: record verified nonsmooth/outward belt action; total-speed causal
probe and faster spatial-entry comparison are proposed only, with no adoption.
[Belt audit and exact reproduction](docs/iterations/2026-11-29/belt-speed-transition-audit/README.md).

### I-106/I-107 simulator-name erratum — 2026-11-29

Recorded summaries, bridge source and installed backend identify Gazebo
Harmonic(gz-sim8.10.0), DART6.19.5 via gz-physics7.5.0 with ODE collision.
Some earlier prose saying Gazebo Classic used the wrong simulator-family name.
Preserve closed reports/snapshots/PDFs/archives, all raw data and old decisions;
this correction changes no physics or metric. Current context revision37 and
dated presentation notes carry the correction and new findings.

### I-106/I-107 evidence closure — 2026-11-29

Gap compact manifest16entries/exactsource12members verified; belt original
five-file manifest, both registered source hash sets and31-member source ZIP
verified. The unchanged10-member local I107 review ZIP remains separate from
older I99–I105 bundles. Two exact PDF reading copies plus original curation
receipt are additionally tracked under belt reading_stage02; original closed
curation/source/bundle untouched. Root selected original-NPZ checks agree,
including final CLI-enabled stage03; this is not an independent full force
reconstruction or another experiment. All529 checked local Markdown links
resolve. Three repeated focused belt contracts are not added as disjoint counts.
No new physics or default promotion. [Validation receipt](docs/iterations/2026-11-29/followup_validation.json),
[root arithmetic stages and reproduction](docs/iterations/2026-11-29/gap-belt-followup-verification/README.md).

### I-107 handoff clarification — 2026-11-29 / source and saved-report review

User asks why small-radius shell motion leads to0→.560m/s and why preparation
starts only5ms early. Clarify:5ms is the command-update interval, not preview
lead time. Existing120ms constant-velocity geometric preview already prepares
B before first20.606s raw loading; saved preparation is active at20.000,
20.100 and20.400s. Those repeated previews are not a reliable600ms forecast.
The20.925 jump is a later support switch, dominated by LQR.546193 versus
rollingFF.014295m/s; the small-radius relation alone does not set that command.

Source review confirms incoming target cancels predicted belt-point tangent
velocity along its available axis; outgoing loaded-contact velocity is only
diagnostic. Geometry/gap eligibility and inferred5%load remove preparation;
there is no persistent continuity requirement with loaded feedback. The user's
earlier matching proposal has merit, but preparation is already present and
loaded takeover also needs attention. A small effective radius reduces one
shell's linear contribution at fixed angular speed, not every source of motion
or independent LQR correction. Keep earlier causal/trajectory limitations.
No new physics, controller change, tuning, tests or acceptance decision.
[Explanation, source and saved evidence](docs/iterations/2026-11-29/belt-speed-transition-audit/reading_stage02/HANDOFF_EXPLANATION.md).

### I-108 — 2026-11-29 / approved handoff implementation and preregistration

Question: user proposes compatible belt speed before contact and continuous
loaded takeover; I107 shows early preview already exists but large LQR steps
appear when inferred belt support becomes active. Implement one opt-in S
diagnostic, no core/default change. Two fresh N/S45s original straight−1rad,
yaw113deg Harmonic/DART,5ms/1ms,caps1.5/.6/.6N m,.6/.6m/s, native estimated
contact/observer/gain bank/FF/120ms preview. No truth or terrain map online.

S changes final beltB only after index4000(20s), remaining enabled toend45s.
Existing preview matching target is active for preview blend>0 ORinferredbelt
fraction>=.05, else0. Alpha targetclip(fraction/.05), bounded alpha change
dt/.120, persistent through chatter. Desired=(1−alpha)matching+alpha*native
appliedB; total amplitude/slew intersection uses ACTUAL prior input±.015m/s
(3m/s² numericalassumption). Missing/degenerate geometry falls back to native
desired with slew still active and recorded; invalid data fails explicitly.
No24s hard restoration. All native components remain available, and a separate
post-native delta closes used requested/applied/clipping/actualinput ledger.

Before outcomes fix original12performancechecks, Nall79 parity, N/Sall79
pre20 and physical/observer/priorinput through20s; fixedevent20–24/full45/
final43–45. Continuation requires lower eventpathpeak, .015heldstep bound,
no new original failures and nonworse wholeacceleration/tilt/angular peaks
and finalgoal/XY/angular maxima (1e−9 numeric tolerance). Full2× andevent1×
videos fixed beforephysics. A pass remains one research case. Alpha+matching+
slew combined cannot isolate individual effects; oldbaselinefailures preserved.
Implementation/contracts/evaluation/media/preflight/freeze precede root GO.
Status now implementation, no physical outcome. Blackout/gap fasterapproach
remain separate unrun proposals. [Declared study](docs/iterations/2026-11-29/belt-handoff-continuity/README.md).

### I-108 prephysics closure — 2026-11-29 / one fixed N/S pair authorized

Final feature10, runner7 and independent arithmetic4 focused contracts pass;
earlier9feature, exploratory7runner and repeatedstages overlap, not additive
test totals or a full repo suite. Rootreviewcorrects reconstructed-ledger
roundoff checks beforephysics, retaining directcopies/actualclip bytechecks;
initial9-contractsource preserved. Alpha zero at firstenabledrow, then bounded
dt/.120; exact scope/fallback/actualpreviousinput/otherchannels match design.
Primary/independent registrationsstage03 andmediastage02 preserve earlier
prephysicsmetadata versions: explicit unchangednativeoutputtrueN/falseS,
matching/alpha/outputcaption and comparable actualBstep field. No outcome tuning.

Protocol114sources/99inputs SHA
`82d08d4a70eb7080317fd42369eab83a92208d69fa555b86ce7e137b406592b7`.
Actualenvironment serial N/Spreflightstage02 both exit0/fullbindingunchanged.
Stage01 both preflightsexit0 butparallelmamba causes cachelockwarning and an
overlystrictstderr-emptyreceiptassertion fails; preserve outputs and correct
execution toserial, no controller/source/physics change. Rootauthorizes exactly
onefreshN45, thenoneS45 onlyafterNvalidall79/actualexit0. No simultaneous
physics,parameter sweep,extraarm or automatically retried physical episode.
Fixed full/eventmedia andalloriginalperformancegates remain unchanged.

### I-108 completed — 2026-11-29 / smoother output, small path gain, not retained

Exactly N45/S45 fresh Harmonic/DART episodes, no retries, bothactualexit0,
45s/9001rows/nofall. Nall79I91exact; S4000pre20rowsall79exact andphysical/
observer/priorinputthrough20.000. Firstinputchange20.000, firstq/v20.610.
Each4000actual1mssolves/800holds/zerofailedholds. All114sources/99inputs
unchanged. Campaign1326files/252,922,440bytes seal SHA
`436cd5b04d8d4ec507f9706ce001cdf5686d47aa3f73c31f4236ca0d13212abe`.

TotalBheldstep20–45 reduces.578787→.015000m/s (with1e−12float allowance),
5000enabledheldrows,359nonzeroactualoutputdeltarows,zerogeometryfallbacks.
At20.605 rawnativeB.255615, matching.008172,alpha.04167; emitted.017091
fromprevious.002091. Nativecomponents/gain/error/refs/observer/preview stayraw;
post-native delta reconstructs actualinputs. S originalnativeoutputunchanged
false/originalnative-onlyINVALID_EVIDENCE remains explicit, declaredpolicyvalid.

Event20–24pathpeak151.014→146.930mm, only4.084mm better; event50msacceleration
4.212→3.622m/s² andwhole4.613→4.541 improve. Wholetilt8.38890deg/angular
1.480095rad/s peaks unchanged. Final2sgoalmax10.619→18.005mm worsens andis
SOLEfailedpairedcontinuationcheck; finalXY46.562→2.350mm/s/fullangularnorm
.296092→.114371rad/s improve. Bothstillfailfullrotation<=.05rad/s. Final
absolute worldZspin.047639→.113657rad/s WORSENS; do not claimyawsettling
improvesfromthetotalnormresult. S11/12originalperformancechecks vsN9/12;
S passespath/finalposition-speed-balance, stillfailsrotation. Goal18mmwithin
absolute20mmcriteriondoesnoterasepairednonworseningfailure.

Independent510reportfieldsagree,max4.44e−16; actualheldinput/command/policy
scope checks pass. Usedtarget is rawcurrentnativebydesign because references
are unchanged; savedNtargeterrors are descriptive, not an additional controller
target or separately exported duplicate strictvector. N's emptyactivepolicy
slewflag is vacuous; actualsameclockN/Sstep comparison is the meaningful one.
Fourindependent arithmeticcontracts separatefrom10feature/7runner; repeated
earlierstagesnotadded. No metrics/gates/tuning/physical rerun after outcome.

Decision: reject thissettingunderthefrozenpairedcriteria; keepnative defaults.
Outputcontinuityworks, buttherecoverydepartureisnearlyunchanged. Do not infer
beltsareinnocent: loadedfeedback remains andclosed-loopcontact/othercommands
diverge. Combinedmatching/loadblend/slewdoesnotisolatewhichmechanismhelps.
Gap higherentryspeed andtotalbeltblackoutnotrun. Preserve allgoodandbadresults.
[Completed study, videos and design](docs/iterations/2026-11-29/belt-handoff-continuity/README.md).

### I-108 evidence/media closure — 2026-11-29

Full451/event81frames all decode; recordedpose/clock/4bodies111geoms checks
pass. Rootreviewencoded20.600/20.950event and35/45fullframes pluseventplot
agreeswithreportedmatching/alpha/raw/usedcontrols andterminalUNHELDlabel.
FullMP4SHA`1efca040685d4c69b17c5b4f8a3da26cfc69ffef334033c958e15bbc3077e7c2`,
eventSHA`136e66597935c1e23637d240ea9a9d7a7a1dc587a3d37621526eb7382bba7b8d`.
FourpagefindingsPDFpreserved; separatequalificationexplicitlyrecords worse
worldZspin. pdftoppm unavailableexit127; sourcefigureQA is not PDF rasterQA.
An inlineQAmetadata syntaxerror occursbeforeoutput, corrected andqualified;
no controller, metric, gate, PDF or physicalepisode changes.

Compact371files/6,830,068bytes, exactsource199verifiedmembers/540,725bytesSHA
`583cc819f36417669dcc0b8c8da60bb63c21228bef9b919a0a047e5e8082beec`.
Full local archive1843verifiedmembers/100,416,305bytesSHA
`3b5d4cfdb968ba1db9e4710de76f8c9c48e00ceaee019b9dac8438513519df4a`.
Allrawexistingfilesunchanged; earlierstudies/bundlesuntouched. Currentcontext39
anddatedpresentationnotesretainmixedresult/pairedfailure/rotationfailure.
SelectedreadingZIP`results/I108-belt-handoff-continuity-review-20261129.zip`
containsvideos/currentcontext/compactstudy, not fullrawbaseline/environment.
Its separate receipt records finalmemberhashes; defaultcontrollerunchanged.

### I-109 — 2026-11-29 / approved simpler-terrain diagnosis

Userrequests flat andflat→ramp/bank→flat straightlineto separate terrain
disturbance/contact transfer/controller effects. Implement6fresh cases:
flat/ramp/bank×N/S0, phase−1rad/yaw0/freeheading, same1.2m+x route at.06m/s,
start1s/ramp1.5s/moving21.5s/plannedstop22.5s/10shold to32.5s. Keepnative
gains/observer/FF/120mslocalpreview/caps1.5/.6/.6N m,.6/.6m/s and5/1ms.
No Mars scene, friction patches, cameras or online map/solver truth.

All3maps share10mmcollisionmesh resolution/bounds (includingflatcontrol),
samefriction/config. CompactC2windowstationsx=.25/.45/.75/.95m. Longitudinal
6degramp endsraisedflat~52.55mm; crossbank h=y*tan6deg*window haslevelcenterline
and0→6→0degcrossslope. Validateanalytic/facet/normal/curvature and physical
ground setup; separate ground verification from trajectory episodes.
S0 usesexactI108 algorithm withenableindex0instead4000, explicitlynewsetting;
onlyB, same120msalpha/3m/s²slew. Do not alteroldI108source/defaults.

This newfixturehasnooldMars79parity claim. Requirepairedinitialstate/observer/
priorinputidentity, rawnative-input checks andactualusedinput/held-chain proof.
Capturefull1ms0–32.5. Fixed12applicationlimits/newclock/endpoint andfinal2s
30.5–32.5, signedcross/along errors, contact/force/command ledgers andterrain
stationentry/exit diagnostics. Center-station crossing is not contact onset.
Ifstuckbeforeterrain, preserve that limitation; no relocation/tuning/retry.
Fixed3full native/S0 videos at2x; geometry/renderingparity required. Freeze
andactualenvironmentpreflight before6serialepisodes. Statusimplementation,
no completedresult yet. [Design](docs/iterations/2026-11-29/simple-terrain-handoff/README.md).

### I-109 prephysics closure — 2026-11-29 / six fixed simple-terrain episodes

Geometry44staticbooleanchecks pass, separately3canonicalmirrorcompiles and
3canonical/analysisOBJbytecomparisons. Sharedmeshguardrejectschangedbytes/spec/
bounds/resolution. Sampledcorridor±.15m maxfacetheight/normalerrors:flat0/0,
ramp12.279µm/.280923deg,bank41.273µm/.967591deg; notexactanalyticfacetnormal.
Bank6deg is transverse/centerline maximum, not resultant/global slope:
sampledcorridormax8.962deg, minconcaveradius.429742m vsR.12. Broadermeshbank
marginfailsandmaxslope34.17deg; keepout-of-corridor/bounds diagnostics rather
thanclaimglobalsinglecontact. Rampplateau52.552mm/concaveradius1.01907m.

Eightfinalfixture/featurecontracts (5meshguards/3S0scope),8runnercontracts
(includinglifecycle) and4independentarithmeticcontracts pass; repeat/exploratory
stages overlap, nofullrepo testclaim. S0guardsimmutableI108sources/settings;
controlenable0issolecontrolsettingchange. Groundverificationuses27fixedroute
corridorpresspoints beforeepisode. Lifecycletracksphysicalobjectbeforeinit,
recordssetup/episode/postrunerrors, releasestrace.sim andclosesphysical finally.

Staticdisplaycompilefirstfailsrelativeassetlookup becausepatchedXMLwasone
directoryaboveoriginal; preservefailedstage/source/error. Correctonlyabsolute
outputpath/XMLlocation, stage02compilesall3. Rendererretainsall33981physical
topvertices/67200triangles, addsbelowgroundskirtforclosedvisualmesh, hides
analyticfield; compiledworldvertexerror1.162e−7m. BankEGLsmokepreviewisstatic
geometry, not a simulatedrobotpose. Fixed3×326frames/censored-armblanking and
profileplan registered beforeoutcomes. NoMarsvisualreuse.

Protocol132sources/34inputs SHA
`ea60b111e139c3508d46ebf44e226445f9337330ac3f9b82fb35a73855942239`.
Sixserialactualenvironmentpreflights exit0/emptystderr/bindingsunchanged.
RootGOexactlyflatN/S0,rampN/S0,bankN/S0 serially,onefreshprocesspercase.
Scientificfalls/incomplete/stalls retained;setup/integrityerrorsstopexecution
beforeanyrepeat. No tuning,newarms,fixturemoves orautomaticacceptance.

### I-109 completed — 2026-11-29 / native passes all three simple fixtures

Exactly six fresh serial Harmonic8.10/DART6.19.5 episodes: flat/ramp/bank×N/S0,
no retries, parameter sweep or extra arms. Each exit0/full32.5s/6501states,
32500actual1mssolves/6500holds/zerofailedholds, no reported physical failure.
All canonical meshes, paired initial physical/observer/prior-input proofs,
actual used-input routing, explicit cleanup and132source/34input bindings pass.
Campaign3531files/576,540,791bytes sealed SHA
`7d65ee8fd7ab651a257f46238936b4393b89691ac44d100cd688463ef2e2e4c1`.
Setup ground checks are not extra trajectory episodes. No old Mars/all79 claim.

Native N passes all12 unchanged absolute application checks on all3maps.
S0 passes flat/bank; ramp fails only final2s full angular norm.050770rad/s
against.05 (native.017425). This is not yaw-spin failure: rampS0worldZpeak
is.009123rad/s. Native final2s maximum goal distances1.387/1.202/.311mm;
S0.407/1.248/.376mm. Native lateral peaks7.046/6.001/28.913mm; S0
7.180/6.785/28.913mm. Corresponding shared timed peaks43.540/31.850/28.939mm
are not sideways departures. No command clipping occurs in anycase.

No severe B jump is reproduced: native heldBsteps.005223/.005731/.011746m/s
already below.015. The slew cap is not exercised; S0matching/loadblend can
still change later history. Shared timed peaks10.850/10.505/8.720s precede
firstmodifiedBinput andfirstphysicaldifference12.735/12.495/13.105s. Flat/ramp
peak support shellB/rim, bank shellA/rim. At banklateralpeak8.720 both current/
previousbeltcommandszero and actual/inferredsupport agree. This excludes an
active belt push at that sample; earlier forces/shellaction/terrain remain
unseparated. B-only policy does not test A handovers or all-belt matching.

Laterregistered all-case recovery audit (not a newgate): after centerx=.95,
first2sdwell with geometricdistance<=.02m, timedvelocityresidual<=.02m/s,
nativeup<=2deg/tilt<=15deg. RampN/S0entries18.045/18.265s, .800/1.040s after
station, confirmation2slater. BankN.045slater; bankS0/flat alreadyqualifyat
station. No exits after firstconfirmed dwell through32.5s. Center crossing is
not lastcontact/impact; zeroelapsed is not zero reactionlatency; alongclock
position and rotation remain separate. Othercases mayfaildifferentconditions.

Primary/correctedindependent5025fieldsagree,max2.842e−14. Root static review
catches undefined`enabled_held_step` in frozen verifier policy audit. Preserve
original; postphysics binding-only wrapper supplies inherited helper, records
runtime source beforearrays; one new full-policy synthetic contract reproduces
NameError then passes binding. Four original arithmeticcontracts remain distinct
from8fixture/feature and8runnercontracts; no fullrepo suite claim.

Decision: keep native defaults. Gentle6deg smoothterrain succeeds at onephase/
yaw/speed; old Marsgap/severedeparture and abruptterrain remain unresolved.
This newroute/yaw/speed/terrain campaign is not a terrain-only ablation of old
Mars. Highergap-entrymomentum nottested. No LQR/observer/gain/cap/defaulttuning.
[Completed results and videos](docs/iterations/2026-11-29/simple-terrain-handoff/README.md).

### I-109 evidence/media closure — 2026-11-29

Three full0–32.5s comparisons at2x,326encodedframes permap; all978decode.
Recorded clock/poses/terminalUNHELD flags,4robotbodies/111geoms and all67200
physical topfaces permap pass QA. Root reviews flat15/32.5s,ramp15/32.5s,
bank15s encodedframes andall4finalfindingssourcePNGpages. SourcefigureQA
is not PDF rasterQA; no PDF rastertoolavailable. Final4pagefindingsstage02
adds no-large-B-step reproduction and rampS0rotationfailure qualifications;
stage01PDF/source retained. PDFSHA
`e37152823434c1f2e36404190f95ec4848281835e529ee03787c10c21fc1400f`.

First flatvideo stage01 fails Path/string API in MuJoCo geometryQA. Preserve
that stage; later render_units wrapper fixes Path→str plus explicitXmetres/
Ymillimetres caption, records inherited/runtime source hashes beforearrays.
All final moviesstage02. No frozen renderer/evaluator/controller source edited.
The earlier static relativeassetpath error is separately recorded beforephysics.

Compact442files/8,993,327bytes. Exactsource177verifiedmembers/485,291bytes,
SHA`225eda76fd69dc4923ead0cf1b410c051d98f2f977ef51e53a135d360bf1e901`.
Full localraw5831verifiedmembers/319,046,702bytes, SHA
`cbe672a85a124d4cfc00bd1b00e7790af5b17e9d7c3f6cb0a1c3d90524cebfd6`.
All previousBASEfilesunchanged; executedprotocol source and laterbinding/display/
reading/curation source labeledseparately. Earlierstudies/bundlespreserved.
Currentcontext40, teammatehandoff anddatedpresentation/reproductionnotes updated.

### I-110 proposed — 2026-11-29 / reduce the bank-entry transient

**Question:** the user recognizes the recoverable I109 bank excursion as the
terrain-transition problem and asks about reasonable perception or algorithms
to prevent it. This entry records advice and a proposed diagnostic, not an
implemented controller, registered protocol or completed physical experiment.
The closed I109 recordings, criteria, sources, bundles and results are unchanged.

Source review confirms native already uses estimated normal for desired lean
and static holding feedforward, with unchanged flat-ground gain matrices.
The120ms incoming-drive preview extrapolates the current local contact plane;
it does not observe a new bank ahead. Momentum-observer bandwidth100rad/s,
normal filter20ms and rim filter200ms/hold are distinct mechanisms. The C2
bank-entry rise spans.20m (~3.3s at nominal.06m/s), so computation/filter lag
alone is not established as the cause of29mm departure. Physical mesh facet
normal, intrinsic equivalent-wrench normal and filtered controller normal are
different quantities. Correct shell/belt identity does not settle this question.

**Recommended sequence, still proposed:** first align those normal/contact
signals, desired/actual lean, actual applied commands and lateral acceleration
over the whole bank entry. If a controller comparison is warranted, distinguish
an ideal-current-geometry diagnostic from genuinely future-geometry preview;
declare each signal's role rather than calling all normal types one truth.
Known simulated geometry is diagnostic information, not evidence of deployable
perception. A future candidate could use terrain preview for a dynamically
consistent balance transition with continuous posture/rate references and
actuator feasibility, retaining LQR and observer-confirmed current support.
Future slope must not blindly replace current holding torque before loading.
No untested gain/filter/derivative addition is accepted as a fix.

Four surrounding depth views and a pose-registered local height-map memory
remain a reasonable way to obtain preview; exact simulated body state can be
used now, without adding full SLAM. Adopt that sensor path only if the relevant
information/controller interface first shows useful bank-entry benefit without
hurting balance, acceleration, path following or final rotation settling.
The prior I84 preparation channel was inactive; I85's mapped extra lean missed
its recovery objective; I87/I88 rate candidates sharpened transients. Preserve
those results rather than presenting cameras, extra lean or faster filtering
as a newly established solution. A belt-load sensor reports support after
loading and does not supply advance bank geometry. Reactive disturbance
rejection remains an alternative for reducing error after contact, with no
guarantee of canceling a previously unobserved disturbance before measurement.

Related primary research: [Vaidya et al., slope/COM estimation and compensation
for ballbot, ICRA2015](https://publications.ri.cmu.edu/operation-of-the-ballbot-on-slopes-and-with-center-of-mass-offsets),
[Miki et al., perceptive/proprioceptive locomotion, Science Robotics2022](https://leggedrobotics.github.io/rl-perceptiveloco/).
These motivate directions; neither validates this active hemisphere/belt robot.
No new source implementation, simulation, parameter sweep or baseline change.

### I-110 approved diagnostic — 2026-11-29 / cameras remain parked

The user asks us to choose and proceed after clarifying that four-view mapping
and extra mapped lean were already tried. Proceed first with saved-data bank
entry diagnosis, preserving native control and the closed I109 data. No new
physical trajectory or perception/controller candidate is included in this step.
Three native I109 maps (flat/ramp/bank), full0–32.5s and fixed focus5–13s,
posthoc with old peaks/results known. Bind scope and12dense/summary/outcome
inputs before own numeric reductions; inspect only schema/source beforehand.

Separate signed whole-COM Newton closure, root-relative balance motion,
recorded-facet/pressure normal, equivalent intrinsic normal, interval/filtered
observer wrench and controller-filtered normal. Align desired/actual lean and
actual held commands from before departure. Descriptive2/5/10mm lateral and
10mm/s velocity crossings require50ms dwell after5s; not acceptance gates or
identified disturbance latency. Compare all three fixtures with the same clock.
Each audit freezes exact source/dependency/input hashes before reductions.
Independent kinematic/frame/force checks and a concise plot/PDF will support
interpretation. No force-cause percentages, no assumption that all discrepancy
is computation lag, no source/default/gain/cap change or renewed camera work.
Local evidence root: `results/bank_entry_diagnosis_20261129/`.

### I-110 completed — 2026-11-29 / early belt action and balance motion verified

Saved-data only: three reused I109 native flat/ramp/bank recordings, same fixed
full0–32.5s/focus5–13s; zero new physical episodes, cameras or controller changes.
Physics freezes5sources/26inputs atstage02, control68sources/335inputs atstage01;
all producer bindings unchanged. Four physics, six control and four independent
focused arithmetic/frame/kinematic contracts pass, not a full repo suite.
Independent MuJoCo recorded-state COM versus analytic kinematics and20selected
quantity comparisons percase (60total, not60tests) pass, with force differences
about2.6e−14N and angle differences about1.05e−7deg. No dynamics integration.

**Main finding:** during earlybankdeparture, loadedbeltA DOESreceive a sideways
command. At7s newA+.023359m/s versusrolling-only−.0000277m/s, beltpreviewweight0,
holdingFFonA0. Inferredload18.247N andpreceding(6.995,7]physicalmean18.248N
separate. SurfaceYcolumn+.999885 gives puretranslation-compatible rootY
−.023356m/s, i.e.downhill; actualbodyrotation/slip also matter. PreviousA
input+.024485m/s. LQRfeedback dominates. At8.72peak bothbelts0/correctshellA;
thatframecannotexonerateearlierloadedA. Thisverifies a controlrequest, notits
unique force/departure share or that the balance action was unnecessary.

Bank8.72 absoluteY−28.913mm. From5s signed shift−28.8825 = COM−16.1876 +
root-relative−12.6948mm. WholeCOMtranslation is real; posturechange contributes
to wheel-center motion too. This is a kinematic identity, not causal percentages.
Atpeak desiredcrosslean5.681deg/actual5.880deg/fullbodytargeterror.203deg.
FocusbodytargetRMS.3049deg; targetup-versusgroundnormal intentionallydifferent.
Normalfilter seededrecurrence, inferredloads, rollingrefs andholdingFFreconstruct
exactly; totalclip0. ObserverintervalforceerrorRMS.000123671N; filteredphysical/
observerintrinsicnormalRMS.002350deg. Controllernormal-vs5mspressureRMS.591661deg
is a different comparison. Data do not support a large momentum-force error.

Descriptive50ms-dwell.5degcross entries: facet6.735→observer6.780→usednormal/
desiredlean6.795→actuallean6.835s. |vY|10mm/s6.790, |Y|2mm6.820/5mm7.080/
10mm7.360s. These are threshold offsets, not identified wall-clock computation
delay/impact latency. Earlybanktransition andlater10.1–10.8shell/rimoscillation
remain separate events. Flat/ramp also showequivalent-versusfacetnormalchanges.

Bank5ms all/admitted Newtonclosure RMS.000161572N,max.002505819N. Discarding
zero-normal tangential rows throughnativepressuremaskraisesRMS.12750N; force
closure mustretain signedforceevenwithoutpositivepressure. Fullandfocus numeric
reports retained. Control[5,13]normalRMS.5944595 vscompletedhold(5,13].5946458
lastpressure comparison differs onlyoneendpoint; independentmaskedseriesagree.

Decision: keepnative LQR/observer/feedforward, camerasparked. Investigate coupled
balance/travel references ratherthanreplaceobserver. Movingdesiredlean with
zeroangularrate/zero-reference-bodyrotation rolling is a specificnext hypothesis;
I87/I88 rate-only regressions remain relevant. Coordinating posture/rate/rolling
references is notimplemented orproven bythisaudit. No causal intervention/fix
or generalrough-terrain conclusion is claimed.
[Findings, timeline and evidence](docs/iterations/2026-11-29/bank-entry-diagnosis/README.md).

### I-110 setup and publication closure — 2026-11-29

Physicsstage01registration mistakenly tries to findthe seal in its ownmember
list; preserve its source/definitions/failure. Exclude selflookup and separately
checkcommonscope sealhash; stage02freeze precedes allnumericpayloadreads.
Publicationstage01 has scalar/local variable-name shadowing before figures;
preservefailedsource/registration, correctnamesonly inreadingstage02. Producer
source/metrics unchanged. FourpagePDF/onepagealignedplot structurallyvalid;
fivePNGfiguresdecode. Rootreviewsall4sourcepages plusflat/bankphysicsplots;
sourcefigureQA is notPDF rasterQA. FinalPDFSHA
`439950c065557f30fb68a3b6df8655f88819242999f5ba25bc2c72a524f1f2fb`.
Newaudit archive and exactsources preserve these stages; originalI109denseinputs
stay in their separatelybound archive. No old studies or bundles overwritten.

### I-110 evidence archive closure — 2026-11-29

Compact161files/4,899,769bytes; exactaudit/dependencysource185verifiedmembers/
694,304bytes SHA`f9615a7c4bd538769606c5c6679837b4557190fde5c3d8b325db514a72bf2ae5`.
Newauditfullarchive172verifiedmembers/103,380,144bytes SHA
`235a99bcab01b271ac2304039fa355eba574b7cef6231f2b95962861f276396c`.
It preserves newderivedseries/source/reports, not duplicateoriginalI109inputs;
those remain bound to the unchanged319,046,702byteI109fullarchive SHA
`cbe672a85a124d4cfc00bd1b00e7790af5b17e9d7c3f6cb0a1c3d90524cebfd6`.
All newauditfiles andoriginal12commonscopeinputbindings unchanged atcuration.
Onehistorical-current sourcehash mismatch is expected for failedpublication
stage01; its exactsource.py remains preserved, currentstage02 never substituted.
Currentcontext41/teammatehandoff/datedpresentationandreproduction notes updated.
No controller/default, oldstudyartifact orpreviousbundle changes.

### I-111 proposed — 2026-11-29 / terrain preview for coordinated balance preparation

After I110 the user reconsiders four surrounding depth cameras and a HAMR-like
elevation map: a reactive balance command during unseen terrain change is not
itself proof of a controller bug. Agree with that distinction, while retaining
the qualification that I110 does not prove the entire29mm excursion necessary
or the LQR response optimal. Observed forward geometry can supply advance
information; predicting exact future support loads, friction and slip remains
a different, uncertain task.

**Proposed hypothesis only:** first test ideal known-bank geometry through a
coordinated wheel-motion/lean/lean-rate transition interface, with current
support and holding compensation consistent with present contact. A map alone
does not make native LQR anticipatory. Preparing lean on flat ground also
requires motion; score pre-entry departure as well as bank departure, balance,
acceleration and final settling so error is not merely moved earlier. Separate
better current-geometry information from actual advance preview. This is an
ideal-information diagnostic, not a guaranteed optimal-performance upper bound.

Reuse existing four-view pose-registered terrain memory only if that interface
demonstrates benefit; do not repeat I85's heuristic extra2deg lean as a new
method. I84/I85 reject particular uses of geometry, not mapping generally.
Exact simulated body pose remains acceptable; no full SLAM is required for a
simulation diagnostic. No implementation, new numerical reduction, physical
trial, accepted parameter/protocol or default change accompanies this proposal.

Primary external reference checked2026-11-29: [HAMR/COMPA repository](https://github.com/cedrichld/hamr_holonomic_robot)
documents simulated RGB-D point clouds and2.5D terrain/traversability planning.
Its rocker-supported multiwheel base and stabilized gimbal differ from this
single-wheel balancing system; it is a mapping reference, not validation of
the proposed balance transition or proof of a four-camera implementation there.

### I-111 authorized design — 2026-11-29 / ideal preview before cameras

User authorizes best project next step. Implement one controlled bank study,
not a new camera pipeline: N native, C coordinated current-information refs,
P sameC plus ideal known-terrain preview. Same immutable I109 bank/straight
route32.5s/−1rad/yaw0/freeheading/caps/gains; full1ms trace. FreshN mustmatch
all50original I109precisionarrays. Each candidate keeps current observer,
contact/gain routing, holding compensation and original LQR matrices.

C sends native observer-derived rawtilt through existing TiltReference cascade
tau.08s/max15deg/s/activation0 and coordinates its whole body angular-rate
reference with the rolling allocation's bodyrotation contact velocity. P adds
future-minus-current ideal-map tilt contrast at NOMINAL route(t+.5,t), capped
at2deg, before the same shaper. Whole native28deg tilt disk retained. Preserve
equivalent-contact/rim offset rather than replacing it by mesh-facet normal.
C contains shaping+coordination (~.16s cascade lag), so C−N does not isolate
coordination alone. P−C tests preview on the same method. Ideal map is explicit
simulator geometry access, not camera/SLAM or future-state/load prediction.

Currentholding/normal/verticalvelocity/gain still use observer support. Rolling
uses current inferred points with RHS including Jrot*Omega_body. Conditional
native-preference boundedLS fallback only if20rad/s joint/.6m/s belt references
would exceed study limits; residual/bound activity remain visible. This is a
kinematically coordinated reference test, not certified dynamic feasibility,
hard constrained LQR or a validated motor torque-speed model. Native gains,
core source/defaults and prior negative trials remain unchanged.

PrimaryP requires20%lower full/moving lateral peaks vsN AND10%lower vsC.
All12I109absolute thresholds unchanged for used andraw-current-native target
views, including full-platform finalrotation. Additional predeclared margins:
whole acceleration/tilt/angularpeaks<=1.10N; movinggeometric/timedRMS<=1.05N;
finalgoal<=N+2mm, XYspeed<=N+2mm/s, fullangular<=N+.005rad/s, alsooriginal
absolute bounds. These are newstudy engineering choices, not hardwarefacts
or retrospective revisions of old gates. Pre-entry to nominalstation5.9167s
andwholepath errors counted; no movingerror earlier tohide failure. Earlier
unfrozen infinitesimal-nonregression draft superseded before new outcomes.

Exactly3freshserialepisodes after source/contracts/registration/actualenv
preflight androotGO, no automatic retry/tuning/newarms. Candidate native-only
identity flags musttruthfullyfalse where refs/output differ; P old no-mapflag
false with separate declared-information guard. Raw andusedrefs/commands/cache
and actualinput propagation audited. Fixed full2x/focus5–13s1x threepanelvideos.
Statusimplementation; no new physical result yet. Scope at
`results/coordinated_terrain_preview_20261129/protocol/design_scope.json`.

### I-111 prephysics closure — 2026-11-29 / three fixed runs released

Approved feature8focused contracts, final runner14 and independent3analytic
contracts pass in canonical environment. Earlier feature8 repeats andrunner
11/12/13 stages overlap; do notadd them orcall this the fullrepo suite.
Reference/model integration smoke binds74sources/5inputs, issues exactlyone
nativecommand eachN/C/P andguards allphysics/design-stepping entrypoints.
Capturedinitial trim/gain seed is explicitly reused, not independentdesign
validation. N matcheswithin1e−12 (largestqpos1.39e−17,command2.03e−22);
C/Pzero-contrastcommands/referencesbyteexact. No physicalsteps inthissmoke.

Static named-model476scalar/topology/Jacobian checks pass, not476tests.
Two XML paths were initially ambiguous; controller mirror includes anextra
terrain-contactbody/geom versusGazebo mirror, shiftingnumericIDs. Preserve
staticstages01/02 andfix explicitpaths/name-basedrobotchecks instage03.
SingleoldN-row verifier smoke passes. PytestROS-plugin collection setuperror
preserved; pluginautoload-disabled canonicalcommand passes. Static3panel
sceneusesoldNinitialpose placeholders, notnewN/C/Pphysicalresults; rootreview
confirmsreadability/actualterrainmesh. No renderer/source metrics changedafterfreeze.

Whole protocol156sources/80inputs SHA
`f751bf829306347a9ddce4306e1e602e90fb49fb40a9a17c897b4121d6f34366`.
Firstregistration-onlyattempt names a nonexistentoptionallegacyExactPhysics.cc;
preservefailedsource/error, restoreoriginalif-existscheck withbinarybindings
stillrequired, thenfreeze. No model orphysicsstartedbeforecorrection.
ThreeSERIALactual-environmentpreflights exit0/emptystderr/allbindingsunchanged.
RootGOexactlyN→C→P32.5s;Nmustfull/all50I109exactbeforeC. Scientificfalls/
incomplete candidatesretained; setup/integrityerrorstopbeforerepeat. No outcome
tuning/newarms. Independentpolicy/numericalverification precedesprimarypaired
decision. Source/gain/cap/defaults remainasdeclared.

### I-111 completed — 2026-11-29 / preview smoother, tracking worse; keep native

**Question/change:** execute the fixed N/C/P bank comparison authorized above,
testing current-tilt shaping plus angular/rolling coordination, then ideal
nominal-path preview contrast, before adding cameras. Exact protocol/gains/
caps/initial conditions remain as frozen. P is primary; C diagnostic. Simulator
is Gazebo Harmonic 8.10/DART 6.19.5 with ODE collision; MuJoCo is a mirror and
renderer, not the physical plant. Exactly three serial episodes complete
32.5 s/32,500 solves/6,500 holds each with actual exit 0, no physical failure,
retry, extra arm or outcome tuning. N reproduces all 50 I109 bank arrays byte
exactly. C/P prefix is exact in 49 compared arrays for 1,084 rows before
contrast at 5.420 s (different no-map flag excluded); physical,
observer and prior input fields also match at activation.

**Observed outcome:** N/C/P whole and moving lateral peaks are
28.913/43.204/68.303 mm. Moving geometric RMS is 11.242/17.496/28.262 mm;
moving timed RMS 13.779/23.180/29.454 mm. All original 12 absolute checks pass
in both used-target and same-state raw-current-native target views, including
the final 30.5–32.5 s window's full-platform rotation. Final-window goal maxima
are 0.311/1.584/0.988 mm, XY speed 1.403/0.663/1.133 mm/s, full angular speed
0.006817/0.021073/0.011377 rad/s. Completion and absolute success do not imply
an improvement over native.

P fails every declared lateral benefit comparison (136.2% worse than N,
58.1% worse than C). Both candidates fail relative geometric/timed RMS guards;
C also fails relative tilt and final-angular guards, while remaining below
the original absolute limits. P lowers whole acceleration peak 1.902→1.124
m/s², tilt 7.145→5.980 deg and full angular speed 0.44610→0.31388 rad/s.
Smoother peaks do not compensate for worse path tracking. Whole lateral RMS
9.023/14.146/22.947 mm and absolute cross-error area 0.1590/0.2585/0.3865 m·s
support that distinction. Prebank peaks 1.124/1.558/1.558 mm remain counted;
no 2/5/10 mm prebank exposure. Held-start exposure extends at most 3.333 ms
beyond nominal entry marker; not an impact/computation-latency measurement.

**Integrity:** independent map stations/C2 normals/tilt contrast, frame/up
derivative, contact Jacobians, rolling RHS, LS and raw/used target checks pass.
Primary and independent reports agree on 3,327 selected values, maximum
discrepancy 2.84e-14; not 3,327 tests. Later post-summary shaper-input/query-clock
audit checks every C/P row and passes without modifying frozen consumers,
criteria or physics. No clipping, active bounds, fallback or solver failure.
C/P have 226/95 rolling residual rows above 1e-8 among 6,501 control rows;
these measure compatibility, not slip/causal force. N's zero is a sentinel.
Actual used-input propagation and unchanged source/input bindings pass.
Campaign seal SHA `0336a2c484adc73c09cf10993e95d6e0d1da3d1c3afc635b1d899b42d3b48dc0`.

**Decision/limitation:** reject both fixed candidates, preserve their negative
results and keep native LQR, observer, feedforward and 120 ms local geometric
drive preparation. Park camera complexity. C combines filter lag and reference
coordination; it is not a coordination-only causal test. P uses nominal future
geometry, not optimized dynamic preparation. Correct kinematics do not certify
dynamic feasibility. One bank/phase/yaw/speed does not refute terrain mapping
or establish the native excursion as necessary. No default/core/gain changes.

**Evidence:** [design/result/media index](docs/iterations/2026-11-29/coordinated-terrain-preview/README.md),
closed primary/independent/comparison and supplemental/root-review reports,
two fixed videos (326+161 decoded frames), four-page findings PDF, preserved
source/setup/test stages and [reproduction](docs/iterations/2026-11-29/REPRODUCE.md).
Four PDF source PNGs visually reviewed; structural PDF check only, no PDF
rasterization claim. Feature 8/runner 14/independent 3 contracts have distinct
scopes; overlapping development repeats and 476 static scalar checks are not
added as tests. The initial real-command smoke reuses captured gain/trim and
steps no physics. Earlier failed setup/registration stages remain preserved.

### I-111 archive closure — 2026-11-29

Compact evidence 363 files/6,426,536 bytes. Exact source archive 354 verified
members/1,083,570 bytes, SHA
`8413ad4f511e6d42b6d2c4631a855f753fc2568e1ea3cc6b1ff3852c52660658`.
Full local archive 2,878 verified members/185,048,098 bytes, SHA
`5b5d4a89a597c02e59c92283476f450d2800ba01067f2cfeadee6a446d335787`.
It includes 42 exact external inputs/26,625,763 bytes separately, not the full
simulator environment or entire earlier campaigns. Original BASE file set and
bytes, old inputs and earlier archives remain unchanged. Root review and later
shaper/clock supplement are included. Curator final-schema media path/QA
assumptions were corrected before its first invocation; original curator
source/correction notes are preserved, not a physical failure or retry.

Current context revision 42, teammate handoff, dated presentation and
reproduction notes now cover the completed negative I111 result. New selected
reading ZIP preserves these notes, compact evidence, source, study guide and
both videos; dense raw/environment remain separate. Its member/hash receipt
and final evidence/link validation are stored beside the study README. No
default/core/gain change or new simulation accompanies documentation closure.

### I-112 proposed — 2026-11-29 / validate dynamics before another preview method

**Question:** after rejected I111, can we reduce bank departure while retaining
native LQR, momentum observer and contact feedforward? This is advice/proposed
work only: no implementation, new array reduction, physical run, accepted
parameters, numerical gates or default change.

I111's correct frame/Jacobian/reference arithmetic is kinematic consistency,
not proof of a dynamically realizable balance maneuver. A smoother lean
transition can still accompany a larger lateral excursion. Whether filter
lag, the chosen reference, physical balance dynamics or their interaction
dominates is unresolved; C combines shaping and coordination, so do not
attribute its regression to coordination alone. Ideal geometry alone does
not establish that the chosen use of preview is helpful.

**Proposed next step:** a bank-specific adequacy check of lateral translation,
lean and drive-response prediction before choosing a model-based improvement.
Use closed native flat/bank recordings first, testing both 5 ms and the intended
planning horizon with the actual fine held-command sequence. Score wheel-center
and whole-COM velocities, body angular response and contact transitions, not
only tiny short-step pose errors. Fix complete entry windows and compare with
constant velocity/rate; preserve errors rather than selecting good anchors.
Declare any ideal known-bank geometry input explicitly. A fit to one nominal trajectory
does not validate response to altered commands; any later small-input probes
need their own declared conditions, limits and held-out validation. I90's
estimated-plane predictor failed its rough-Mars dynamic-increment screen,
so neither trust that model automatically nor treat that old failure as a
completed test of this simpler bank. No gain redesign/optimizer should follow
an inadequate response model.

Only if that model is adequate, consider an offline short bank-transition
plan for lean, wheel-center motion, velocity/acceleration and drive inputs
together, with actual total-command limits and rate/change costs. The existing
5 ms LQR would track the plan; this is a proposed reference-generation layer,
not adoption of the earlier unsuccessful online MPC. A hard constraint in the
planner would still require checking the feedback-corrected total input.
Retain full-route cross peak/RMS, balance, goal arrival and full rotation
settling, including preparation motion and later recovery. One nominal
optimization is not evidence of robustness across phases/maps. Camera work
remains deferred; no new broad sweep is authorized by this advice.

Related primary reference checked2026-11-29: Nagarajan and Hollis,
[Shape space planner for shape-accelerated balancing mobile robots (2013)](https://publications.ri.cmu.edu/shape-space-planner-for-shape-accelerated-balancing-mobile-robots).
It uses dynamic constraints to plan posture trajectories that produce position
motion, with ballbot experiments. Its different mechanism/terrain does not
validate our hybrid shell/belt model or guarantee improvement here. No code
was reused. Evidence for this proposal is the unchanged I90/I110/I111 record.
The completed I111 bundles/receipts remain historical snapshots at007d0f6;
this later proposal does not revise their outputs or acceptance criteria.

### I-112 authorized design — 2026-11-29 / fixed-window flat and bank model audit

User authorizes the immediate model check. Reuse closed I109 native flat_N and
bank_N only; no Gazebo episode, live LQR/observer/default change, camera arm,
gain redesign or planner. Private MuJoCo integrates the unchanged existing
EstimatedPlanePredictor, distinct from the recorded Gazebo Harmonic/DART plant.
At each anchor use current simulated q/v, inferred point/normal/load/friction,
fit under previous applied command, and replay exact future 5 ms recorded
inputs without averaging. This is offline known-input plant validation, not
an online forecast of future feedback outputs. No future measured state,
contact/estimate update or actual terrain geometry enters the forecast.
Existing transition() resets its own integration/warmstart at predicted q/v
every 5 ms; preserve that API behavior and the fixed initial plane.

Before forecast outcomes, fix starts5.000–19.000 inclusive: every5ms for5ms
predictions (2,801/map), every50ms for0.5s predictions (281/map,100fine nodes
each). All starts/failures retained. Score root and whole-COM world velocity
increments, world angular increments and body-up errors independently for
each map/horizon against constant velocity/rate. Long worst-interior and
lateral-Y errors, contact-family changes and fit residuals remain diagnostic.

Inherit I90's20%RMS/35%max relative dynamic error rules and20%RMS improvement.
Short linear floors0.2/1mm/s, angular.002/.010rad/s, up.01/.05deg. Long floors
2/10mm/s,.020/.100rad/s, up.5/2deg. These are prospective engineering adequacy
choices, not hardware facts. Actual dynamic increments must exceed RMSfloor
for informativity; otherwise no PASS. Accuracy/integrity failure remains FAIL,
otherwise insufficient excitation is INCONCLUSIVE. Baseline improvement is
not applicable for uninformative groups; RMS/max/up/integrity still apply to
all groups. This pre-outcome refinement from I90 changes reporting semantics,
not accuracy limits. Long cross-position5/15mm
is descriptive, not an alternative acceptance gate. Known prior I109 tracking
and I90 model outcomes are acknowledged; new forecast errors not yet read.

Primary/independent COM/frame reductions, focused contracts and source/input
snapshots precede root GO. No outcome tuning or favorable-window rescue.
An adequate nominal replay would still not establish altered-input derivatives
or stability. [Fixed study design](docs/iterations/2026-11-29/bank-model-validation/README.md);
machine scope `results/bank_model_validation_20261129/protocol/design_scope.json`.
Status implemented-in-progress, no new numerical result yet.

### I-112 preforecast closure — 2026-11-29

Final producer9 focused contracts pass (includes earlier8 plus one seal-path
guard; not17); primary3 and independent8 have separate scopes. Independent
earlier7 overlaps final8. The producer's initial receipt incorrectly says9
for its actual8-test stage; preserve receipt and explicit count correction,
do not invent a test or add repeats. Named robot masses/inertias/body frames,
joint axes and q/v addresses match between the controller and Gazebo XMLs on
both maps; this is static scalar coverage, not additional physical trials.

Producer stage01 preflight fails before payload reads/integration: original
I109 seal paths are relative to campaign, not study root. Preserve exact
registered source/exit1/error. Stage02 fixes only the namespace lookup while
checking all original file hashes and adds its focused guard. Canonical
preflight then exits0/empty stderr with source/input identities unchanged.
Environment verified Python3.12.16/NumPy1.26.4/MuJoCo3.16.0. No model, accuracy
criterion or forecast retry is involved in this setup correction.

Whole protocol freezes83source/429input files plus four consumer/producer
registrations and receipts before forecasts, SHA
`252be026f34252a07d3959e167ab549e65b2b1d2aa07e2051ec73d025d814c34`.
Root GO launches one durable producer for both cases/horizons with actual
observed-exit receipt. A long forecast shares its first node with the short
forecast at281/map starts; these are not independent trials. Total5,602start
calibrations; if all holds complete,306,200private1ms model steps. Zero new
Gazebo episodes, no LQR/observer/gain/default/planner change. Frozen consumer
sources stay unchanged; any later comparison/curation source is labeled later.
Status forecasts running; no adequacy result asserted here.

### I-112 completed — 2026-11-29 / integrity passes, all model conditions fail

**Experiment:** the frozen current-plane predictor audit completes with actual
exit0/empty stderr. All2,801 short and281 long forecasts on each of the two
closed I109 native flat/bank recordings complete with every node/hold retained.
Shared first-node histories are byte exact. There are5,602calibrations and
61,240unique5ms modelholds/306,200private1ms MuJoCo steps; zero new Gazebo
episodes. Sources83/inputs429, seven receipts and four registrations remain
unchanged. Producer seal SHA
`76ae428ebd1a01da2610acca2796446ffc57ef892a1d94958e248f165376a272`.

**Outcome:** all four case/horizon conditions FAIL prospective dynamic accuracy,
while all input/state/current-plane/frame/model/coverage integrity checks pass.
Every dynamic group is informative; no low-excitation classification rescues
a case. Root velocity RMS error flat/bank at5ms is2.004/1.975mm/s versus
allowed.434/.521mm/s; COM1.111/1.233mm/s and worldangular.008460/.008217rad/s
also miss their respective dynamic criteria. Short up RMS≈.00146deg passes,
showing why small short-step pose/up errors alone do not establish adequacy.

At0.5s rootvelocity RMS error flat/bank is.161813/.214737m/s versus allowed
.005662/.005219; COM.188069/.150769m/s; worldangular2.001292/2.070056rad/s;
up16.556/16.675deg. Constant-current-velocity root RMS error is only
.028310/.026094m/s, so the nonlinear forecast is about5.72/8.23times worse.
These are3Dworldvelocity norms, not actual lateral departure. Long cross
position RMS13.659/28.415mm, peak105.640/130.345mm is descriptive, not an
alternate gate. Whole100node interior diagnostics remain preserved.

All initial load fits bracket; existing tolerance passes2,769/2,801flat and
2,726/2,801bank starts. Misses remain scored. A good initial scalar force fit
does not validate future motion. Different-solver endpoint support-family
mismatches32/281flat and46/281bank are descriptive, not a unique causal proof.
Independent COM/frame/reductions agree on7,365selected scalars and92shared
arrays, maximum difference2.84e-14; those are comparisons, not tests.

**Decision/limitation:** stop conditional dynamic reference planning/gain
redesign under this model; keep native LQR, momentum observer, FF and120ms
geometric preparation. This private dynamic predictor is absent from native
and I111C/P, so its failure does not itself cause/explain their departures.
Current-wrench observation and forward contact/motion prediction are distinct;
I110's observer evidence remains valid. Flat failure shows changing physical
terrain is not required for the forecast mismatch, but does not uniquely
separate current-plane representation/calibration/contact solver/warmstart/
other assumptions. No ideal-map forward model or changed-command derivative
validation is claimed. No outcome tuning, new gain/controller/camera/planner
implementation or acceptance change follows.

**Setup/publication:** retain failed producer stage01 preflight and exactsource,
corrected producer stage02, actual8-test count correction and final9(includes8),
primary3 and independent8(overlapping earlier7). No fullrepo suite claim.
Publication stage01 relative CLI path fails before report reads; same frozen
source with absolutepaths succeeds in stage02. Final findingsstage03 is a
separately bound later explanation-only wrapper clarifying predictor scope;
all numerical reports/criteria unchanged. Failed/successful prior stages remain.
Publication QA stage01 fails on a comparator-count summary-key lookup after
its artifact checks; preserve source/error and corrected QA stage02. No
forecast, model, metric or gate changes accompany that presentation fix.

**Evidence:** [completed study and PDF](docs/iterations/2026-11-29/bank-model-validation/README.md),
primary/independent/comparison reports, producer closure review, exact source,
all-condition plots and [reproduction](docs/iterations/2026-11-29/REPRODUCE.md).
Current context revision43 and dated presentation/teammate notes distinguish
this failed planning-model gate from the unchanged successful native fixture
runs. Original I90/I109/I110/I111 evidence and bundles remain immutable.

### I-112 archive closure — 2026-11-29

Compact120files/7,947,539bytes. Exact source/metadata archive124verifiedmembers/
486,397bytes SHA
`77a0b551c1d6db5caff74c60def86867d5bfff57758d4ddf264d25f1af77928a`.
Root83frozen sources appear once; differing earlier failed/tested and later
sources are separately labeled. Identical nested code snapshots are replaced
by hash/path cross-references in this source archive and remain at original
paths in the full raw archive. Full local archive813verifiedmembers/
91,895,674bytes SHA
`5ce88a457c1134adbe6e894206e181e85b453df09dbbe362f932525c09b63772`.
It includes426externalinputs/59,502,120bytes, not the simulator environment.
Every tar member's size/hash is verified. Original new-study file set/bytes,
bound old inputs and earlier campaign archives remain unchanged. Root review,
producer closure, all four failed conditions, final findingsstage03 and
QAstage02 remain explicit. No new video is generated because no new Gazebo
robot motion was recorded. The selected reading ZIP includes the PDF/plots,
compact evidence/source, current context43, notes and study guide; its external
receipt and validation remain beside the study README. No model/controller/
observer/gain/default changes accompany closure.

### I-113 authorized — 2026-11-29 / baseline demonstration trajectories

User requests more trajectories/videos on the simple bank, flat ground and
Mars terrain after deciding to retain native. Plan nine fresh serial Gazebo
Harmonic/DART episodes: straight, S and figure-eight on each map, with native
LQR/momentum observer/inferred-contact FF/120ms geometric preparation, original
gains, .6m/s operating belt caps and one fixed −1rad shaft start. No controller,
observer, heading, camera or predictive-model candidate; no robustness claim
across initial phases. Every case includes a10s goal hold and original full
rotation settling requirement. Preserve every unsuccessful case and setup fix.

Reuse I10910mm flat/bank physical meshes and exact straight1.2m/.06m/s reference.
A fresh flatstraight lead must reproduce all50 I109flat_N precision arrays
before eight more cases. New smooth S/eight local paths fit the same bank
footprint; timing fixed from reference geometry before outcomes. Mars uses
actual unmodified MarsYard DEM+rocks/lava, with the same local references at
the existing fixed site/frame after static map checks. Frame placement is
explicit; this is not a terrain-only causal experiment or old-Mars parity claim.

Initial scope `results/baseline_demonstration_suite_20261129/protocol/design_scope_stage01.json`
precedes static fixture/source review. Final timings/map coverage and accepted
protocol remain pending; no physical result yet. Freeze source/inputs and
I10912absolute application criteria, verify actual environment, then root GO.
No outcome tuning or automatic physical retry. Record completion separately
from path/balance/goal/full-angular settling. Fixed all-case full videos and
trajectory/metric PDF will retain entire goal holds and all failures. Dense
videos/rollouts remain local/shareable; exact source/compact evidence tracked.

### I-113 design approved — 2026-11-29 / nine fixed demonstration cases

Before new static map reductions/physics, approve straight originalI10932.5s;
S[1.2u,.12sin2πu] moving45s/total56s; eight[.6(1−cos2πu),.12sin4πu]
moving128s/total139s. S/eight use analytic quintic progress with zero endpoint
velocity/acceleration. All start1s and holdgoal10s; conservative reference-speed
bounds≈.06m/s. SameLOCAL reference geometry/clock on all maps, flat/bankR0/
origin0/yaw0, MarsR113/site[−2.4,10]/yaw113 on nativeDEM+originalfeatures.
No controller/gain/observer/predictor change or measured-state reanchor.

Run serially route-grouped: flatstraight(all50paritylead), bankstraight,
Marsstraight, threeS, threeeight. Lead usesoriginal1mstrace; other8record5ms
state/command/contacttruth with1msphysics. All-success expected136,509control
rows/136,500holds/682,500physicssteps; completion is separate from acceptance.
Keep original12application criteria and fixed final2s fullangularnorm gate.
Timed/spatial/phase-local errors are distinct, with figure8crossing limitation.
Preserveall physicalfailures andnoretry/tuning; setup/integrityerrors stop before
any separately recorded correction/resume. No new physical result yet.

Media fixed before outcomes: three full3terrain routevideos2x andthree fixed
goal10s clips1x,20fps/sharedphysicalclock/actualphysicalmesh tops/alloutcomes.
No invented post-terminal movement ifa case stops early. Final scope stage02
and [study README](docs/iterations/2026-11-29/baseline-demonstration-suite/README.md)
retain the earlier proposal stage01. Staticcoverage/roughness/clearance, source,
contracts, canonicalpreflight androotGO remain required before physics.

### I-113 static fixture review — 2026-11-29 / unchanged routes retained

Seven focused fixture contracts pass, including accumulated5ms clock endpoint
clipping for the new analytic curves. Static source/asset bindings precede
route/DEM reductions; zero physics and no new case outcomes. All9 sampled
corridor coverage/spec roundtrip/start feature-clearance review flags pass;
native Mars rock/lava XY clearance lower bound is at least1m (sampled/capped,
not a continuous collision certificate). Exact native DEM mesh is generated
and bound; no terrain resampling/threshold tuning/site search.

Mars straight historical moderate screen:11.288deg corridor slope/48.1mmrelief;
S11.288deg/73.1mm, both pass. Mars eight12.385deg/67.8mm fails only the old
12deg slope screen. Root retains that exact failure and approves the unchanged
case as rough-stress/outside moderate slope screen, not a relaxed pass. Bank
corridor full slopes straight8.96/S15.02/eight13.92deg reflect offcenter
longitudinal window gradients; nominal6deg transverse grade is not a global
slope bound. No single-contact guarantee is inferred. Root map review stage01
binds these decisions before physics; source/contracts/canonical preflight and
rootGO remain pending. Expected682,5001ms steps mean controlled recordings,
excluding separately documented ground/setup solves.

Legacy native summary along/cross uses the INITIAL fixed axis and remains
provenance only for new curves. Official scoring recomputes timed XY, nearest
spatial distance and current-reference tangent/normal errors from raw states
and the frozen analytic route. No global controller/summary code is modified.

### I-113 prephysics closure — 2026-11-29 / fixed serial campaign released

Fixture7, runner13, primary4 and independent8 focused contracts pass in
separate scopes; repeated frozen-source executions overlap and are not added
or called a full repository suite. Independent reference/phase/tangent/frame
arithmetic matches all9 fixtures at4,097 uniform-time samples, max2.22e−14.
Static3terrain display smoke is reviewed: old pose transformed for display,
explicitly not new simulation results; actual mesh tops/declared frames match.
Driver uses atomic exclusive receipt publication, PID/start-time identity,
single-coordinator lock, actual exit/cleanup checks and no physical retries.
Closed valid jobs can resume without overwrite or duplicate simulators.

Whole protocol151sources/84inputs SHA
`34746a395c7fb2b44bae3cfc0cf05a87ba2030cbcef383bc2a4ca283ca7309ad`.
All four consumer registrations are included; a prefreeze registration-only
wildcard amendment adds the PDF registration, preserving the earlier helper
in the13contract source snapshot. No tested controller/batch policy changes.
Nine SERIAL canonical preflight-only calls exit0/empty stderr, before physics.
Root rechecks every source/input binding and releases one durable batch,
monitorPID457356, with actual coordinator exits outside the sealed campaign.
First flatstraight must reproduce all50 I109 arrays before the other8.

No controller/observer/gain/default/limit changes. Source counts are file
bindings, not coverage/test counts; held-state rows and data/truth
boundaries remain original50 fields. Expected controlled steps exclude
separate ground-check/setup solves. Scientific failures remain scored/visible;
setup/integrity errors stop before any separately preserved correction.
Status nine-case execution started, no new performance result asserted here.

### I-113 lead completed — 2026-11-29

Fresh flat_straight_N reaches32.5s/6,501rows with observed process exit0,
no physical failure and valid cleanup/source/input ledgers. All50 original
I109flat_N arrays match byte for byte, including the terminal unheld row.
The serial coordinator therefore advances to bankstraight andMarsstraight,
then the six curved cases as frozen. This establishes baseline reproduction,
not a completed nine-case suite or new controller improvement. Full scoring
and media remain pending; no source/settings are changed from lead outcomes.

### I-113 closed straight/S groups — 2026-11-29 / six of nine cases

Three straight32.5s and threeS56s recordings reach their full physical horizons,
all observed exits0/no physical failures/valid cleanup. Flat/bank pass all12
fixed application checks for both routes. Marsstraight fails moving spatial
RMS/peak and both final settling checks; MarsS fails both final settling checks.
Completion is not acceptance. No controller/source/gate/physical retries.

Straight timed peaks flat/bank/Mars43.540/28.939/175.437mm; spatial peaks
13.052/28.913/173.561mm. S timed peaks111.291/111.291/91.247mm versus spatial
peaks13.592/21.144/70.357mm: timed lag is not the same as sideways departure.
Final2s S goal maxima flat/bank/Mars.315/.304/20.502mm; fullangularspeed
.391/.133/6.535deg/s. Keep fixed.05rad/s (2.865deg/s) rotation criterion and
all10s goalholds visible. Slow free-heading rotation under that threshold is
not a zero-spin or commanded-heading claim. Eight runs remain in progress.

Primary and qualified independent reductions agree separately for each3case
group:719scalar/78series pergroup, maxscalar≤1.78e−15/maxseries≤5.31e−15.
These are metric comparisons, not physical episodes or repository tests.
Evidence `evaluation/{straight,s}_stage01`, `verification/straight_stage02`,
`verification/s_stage01`, `verification/comparison_{straight,s}_stage01` under
`results/baseline_demonstration_suite_20261129`; fixed straight full/goal clips
closed and decoded. Final9case aggregate/media/preservation remain pending.

### I-113 independent metadata correction — 2026-11-29 / analysis setup error

Preserve original `verification/straight_stage01` INVALID_EVIDENCE report:
independent verification incorrectly required generated Gazebo/mirror JSON
templates to contain.6m/s belt caps. Existing operating-cap policy intentionally
keeps ALL3 design/template JSONs at.3m/s and their original fingerprint, while
changing live physical/mirror bounds to.6m/s. Original physical input ledgers,
gain identities and metrics were valid; this was an analysis metadata error.

After straight outcomes, separately register later metadata-only wrapper
`analysis/template_cap_binding_registered_stage01`, SHA
`ec6f7746494a0d46c35eb077f1d73290ddd828ec4af239b03971092a65a8b81b`.
Three focused contracts pass, including rejection of wrong template/live caps.
Corrected `verification/straight_stage02` checks all3 templates.3/fingerprint
and live.6 bounds separately; all3 case-integrity checks now pass. Exact proof
`analysis/template_cap_metrics_same_stage01/report.json` SHA
`00c38b7f9ad840378b61528d498384751b82729278f026886799a0b47b44e4a2`
shows every performance/window/coverage field unchanged and all78 signal arrays
byte-exact. Only declared metadata validity changes. All151 frozen sources and
84 inputs remain unchanged; no physics rerun or threshold/metric change.
Reuse this same registered wrapper for S/eight, qualify its later registration,
and retain both stages/source rather than replacing the failed first report.

### I-113 physical campaign closed — 2026-11-29 / all nine retained

All9 predeclared episodes reach their full32.5/56/139s horizons with no physical
failure, no retry/intervention and observed coordinator/allchild exits0. Later
`runner/closure_audit_stage01/report.json` passes: every50field schema, held
clock/input/bounds/native ledger and cleanup valid; leadall50 I109 arrays exact.
Totals136,509recorded5ms rows,136,500actual held5ms commands and682,500controlled
1ms steps. Full1ms force telemetry is retained only for the lead; other8 step
counts are supported by5ms ledgers and frozen5×1ms stepping, not fullsubstep
force recordings. Ground-check/setup solves remain separate.

All151 frozen sources/84inputs and5,470 bound/sealed files remain unchanged.
Campaignseal binds5,466files SHA
`a03212d881113c1da261f2249d569189e7b0a0fda143126e3f1f186b8288a432`.
CanonicalPython3.12.16/NumPy1.26.4/MuJoCo3.16.0; pkg-config confirms
gz-sim8.10.0/gz-physics7.5.0/DART6.19.5, ODEcollision. MuJoCo remains controller
mirror/display, not plantphysics. The lateraudit source/inputs are bound before
its own reads, after physical outcomes; not a prephysics registration or extra
experiment/testcount. Nine-case performance/media aggregation remains pending.

### I-113 analyzed — 2026-11-29 / five full passes, four limitations retained

All9 primary/qualified-independent reports close. Bank straight/S/eight and
flatstraight/S pass all12 fixed checks (5/9). Flat eight fails only final2s
goal-position portion:38.184mm offset, essentially stationary, fullangular
maximum.052deg/s; no cause isolated. Marsstraight fails moving geometric
RMS54.479mm/peak173.561mm and both settling checks. MarsS fails both settling
checks (finalgoal20.502mm/fullangular6.535deg/s). Marseight fails only full
rotation:4.292deg/s despite finalgoal.440mm/XYspeed.239mm/s. These are final2s
maxima; fullangularnorm is not worldZ yaw. No threshold is relaxed.

Eight moving spatial RMS flat/bank/Mars5.638/8.285/18.206mm and timed peaks
78.742/78.742/79.398mm. S timed lag vsnearest-path departure remains distinct.
All9 integrity checks pass and exact leadall50 matches. Lossless independent
merge checks all234series byte-exact to its three qualified group reports.
Finalcomparison agrees2,051 selected scalars/234series, maxscalar2.22e−15/
maxseries5.55e−14. Group719scalar/78series comparisons overlap this final
aggregate; do not add them as independent tests or new episodes.

Evidence: `evaluation/completed_stage01`, `verification/completed_stage01`,
`verification/comparison_stage01`, preserving all three route-group stages and
the earlier invalid-metadata stage. Decision retain unchanged native baseline,
use successful bank footage and honest Mars/flat-eight limitations for the
presentation. This is broader demonstration, not a new controller improvement,
terrain-only causal comparison or fix for old gap/phase failures. One−1rad
start and declared mapframes limit generalization. Six fixedvideos/PDF are
being finalized; compact/source/fullraw preservation and finalQA remain next.

### I-113 media reviewed — 2026-11-29 / six clips and four-page findings

All six fixed videos close with actualexit0 and all2,881 encoded frames decoded:
three full3terrain route comparisons2× (326/561/1,391frames) and three complete
physical10s goalclips1× (201each),2160×1080/20fps. No case/hold is removed.
Recorded Gazebo poses use actual physical mesh tops; native Mars preserves
sourcevertices/faces and worldfeature poses, not resampled dynamics. Camera
framing includes all actual/reference paths at the same physical clock.

Preserve preregistered PDFfindings_stage01. Later registered qualification
stage02 discloses the independent template/live-cap metadata correction.
Actual PDFium raster review finds page2's1×3plot legends obscure tinytraces;
later display-only stage03 uses3×1larger equal-unit plots/outsidelegends.
Allnine traces, fourpages and metrics remain; stages01/02/source are retained.
FinalPDF SHA`e684a1b74fae419d2c67722a012740d4e14823a7e249342deea22623def793ec`.
Actual rasterpages1/3/4 are pixel-exact to the reviewed stage02 PDF; finalpage2
is directly reviewed. IsolatedPDFium159/pypdfium2.5.15.2 is an external reading
tool, not an install/change to the plant/controller environments.

Rootreview `publication/root_review_stage01/report.json` binds six viewed encoded
frames, all6 producer decode manifests and all4 actual PDF rasters. A full-image
tool viewer briefly makes HUD text look clipped; direct source/encoded crops
are clear, so no video defect/re-encoding is inferred. This is later visualQA,
not new physical evidence or extra tests. Finaloutputs/source/failedstages are
now ready for compact/raw preservation; no controller/default adoption.

### I-113 preservation setup correction — 2026-11-29 / no new physics

First curator attempt stops during prevalidation before compact inventory or
archive output creation. Finalpublication manifest correctly uses repository-
relative `results/baseline_demonstration_suite_20261129/...` keys; prepared
curator accepted only study/publication-relative keys. This is a preservation
resolver error, not an invalid physical/media/scoring result. Preserve failed
source/error receipt and make a later outside-BASE curator copy accepting
repository-relative paths while retaining the original BASE/ROOT explicitly.
The delivery resolver gets the same correction. Original151 frozen sources,
84inputs, study files and finalmanifest remain unchanged; no simulation,
reduction or publication rerun. Archive correction/source/error history must
be explicitly included in compact/source/raw preservation, since its new files
are outside the immutable study BASE. Finalpreservation remains pending here.

### I-113 preserved — 2026-11-29 / final evidence and delivery preparation

Corrected outside-BASE curator exits0. Compact563files/19,302,543bytes plus
exactsourcearchive251members/690,225bytes, SHA
`d65fcceda36b8e395853381336a1397a5715de13920e703aa05b08eb97290d4e`.
Original151sourcebindings appear once; identical nestedcopies hashmap to them,
with laterregistered metadata/aggregation/publication source accurately labeled
post-outcome. Failedcurator source/error/diff and correctedoutsideBASEsource
are explicitly included despite their location outside the study.

Full localrawarchive `results/I113-baseline-demonstrations-full-evidence-20261129.tar.gz`
has8,400regularmembers/697,213,475bytes, SHA
`4c2acd129b7904fa8472e30ddbe4cbddf9b1a67e76ece448c26fb67176d174fe`.
Every source/raw member size/hash verifies. Entire original BASEfileinventory/
bytes and externalinputs remain unchanged. Receipt SHA
`2652974a3bc8d842d8eecbd7ec913742b662de872ce2134119f3ebe6cb813c85`.
Preserve oldINVALID/qualifiedproof, PDF01/02/03 androotreview; no newphysics.
Successfulpreservationcommand uses canonicalenv with
`results/baseline_demonstration_curation_20261129/curate_stage02.py`.

Presentationdelivery path
`results/I113-baseline-demonstrations-presentation-20261129.zip`: allsixvideos,
finalPDF03, currentlearning/handoff/iterationnotes, compactreports/exactsource
and internalmemberhashes, with separatefullrawarchive path/hash. Delivery is
packaging of closed evidence, not an extra experiment. Its finalbytes/member
verification receipt stays beside the named localbundle; videos/raw are not
silently claimed tracked. All5passing and4limited cases remain visible, native
defaults unchanged. Finaldatedpresentation/contextrevision44 reflect this story.

### I-114 — 2026-11-29 / authorized long Mars demonstration, proposed

Question: can the unchanged retained baseline demonstrate a much longer,
visibly broader route through representative native Mars terrain, rather than
the1.2m local paths in I113? User requests a larger/longer demonstration through
varied terrain. Exact route/site/yaw/clock remain pending geometry-only review;
no physical experiment or performance result is asserted yet.

Keep original native LQR/momentum observer/inferred-contact feedforward and
120ms current-plane geometric incoming-drive preparation, phase−1rad/free
heading, live belt0.6m/s with original0.3m/s design/templates/gains. Gazebo
Harmonic/DART/ODE collision is the plant,1ms physics/5ms feedback; exact
simulated state/encoders remain accepted. No camera, SLAM, terrain-aware online
planner, solver-truth commands, new estimator or private dynamics predictor.

Inspect actual native MarsYard2021 DEM and original rock/lava geometry before
selecting one smooth longer route. Bound source/assets before static reductions;
preserve selection history and explicit geometric stress-screen failures. Aim
for substantially more travel and multiple terrain transitions; do not claim
the12cm-radius robot can traverse every feature of the47m yard. Freeze final
reference/clock, source/inputs, scoring, views and no-retry policy before root
GO. Retain original12 application checks and final2s fullangularnorm; completion
is separate. Full route/goal footage and terrain/trajectory/results plots retain
failures. Baseline I113/I109 evidence remains immutable; no tuning from outcomes.

Initialscope `results/mars_long_demonstration_20261129/protocol/design_scope_stage01.json`.
Compact/source/iteration evidence will be tracked under dated docs, with large
videos/rollouts local or in a named shareable bundle. Next: static overview,
geometry-selected route and spawn/coverage review, then canonicalpreflight.

### I-114 static candidate01 rejected — 2026-11-29 / zero physics

The geometry-only firsttour is11.951m, nominal0.06m/s, requestedphysicalend
211.685s. Static `fixture/validation_stage02/report.json` binds nativeDEM and
originalfeatures. Coverage/regularspline/spec roundtrip pass, but spawn is only
142.048mm from projectedbigrock versus fixed200mmreview floor. Lava geometry
reaches177.312mm aboveDEM along the route, exceeding the120mm wheel radius;
this is not the initially expected modest~60mm edge. Corridorfacet slope max
25.388deg,95th17.673deg, totalDEMrelief273.577mm. All three old moderate
screens fail and remain failed; no physical trial is justified for this start.

Rootrejects beforephysics and authorizes one geometry-only westward revision
through broader variedDEM/grades, with modestfeatures only if measured sizing
supports them. No performance outcomes were read/used, no controller/reference
math change or newforce sensor. Preserve rejectedcandidate/source/report and
rootdecision `protocol/root_map_review_stage01.json`; do not replace them with
revisedroute evidence. A longer tour does not guarantee traversal of every
native yard obstacle. Finalroute/protocol/physics remain pending.

Reference-check setup history: fixturecontractstage01 has5of6pass, one finite-
difference velocity check fails at about1.2µm/s under an unnecessarily strict
absolute2e−7m/s+relative1e−5 tolerance. Existing nativeSplinePath uses40000point
arc lookup/interpolation, so exactanalytic inverse claims are inappropriate.
Preserve that failedsource/receipt; correctedcontracts use declared absolute
1e−5m/s/relative2e−4 FDvelocity tolerance. Reference/controller/v/a commands and
all12 performance thresholds remain unchanged. Repeatcontracts overlap earlier
checks and are not a summed/full-repository test count. Actual errors remain
reported; this is verification of a known numerical approximation, not tuning
from robot performance. Staticmap reductions follow their source registration.

### I-114 revised-route static setup — 2026-11-29 / still zero physics

Preserve candidate01 snapshots before changing waypoints. Candidate02 moves
west of the oversized lava through a broad grade/rough-DEM tour; its registered
source precedes its own map reductions. Six reference contracts pass for that
revision, with measured FDvelocity discrepancy9.367e−7m/s and FDacceleration
4.652e−8m/s² under the stated approximate-arc tolerances. Overlapping reruns
remain one six-contract scope, not twelve tests or full-repository coverage.

Validationstage03 stops on exclusive creation of already-retained
`mesh_expectations.json` from candidate01. It describes the same unchanged
nativeDEM/assets. Preserve failedsource/error/partial outputs. Stage04 first
requires exactmetadata equality and then reuses it, never overwriting; revised
waypoints, native reference and controller remain unchanged. Staticvalidation
is still pending here; no simulation or performance outcomes exist.

Wholeprotocol preparation also explicitly treats older registration/source
bindings as historical data: their original source paths now contain newer
candidate code, so bind the preserved registered snapshots at their actual
paths instead. Final current source remains the executable binding. This is a
prefreeze helper review correction before its execution, not a physical or
completed protocol failure; no earlier evidence is overwritten.

### I-114 static route approved — 2026-11-29 / stress demonstration, no physics yet

Candidate02 `fixture/validation_stage04` closes. Root views fullmap/routezoom and
height/grade/feature profiles. Allmandatory coverage/regularcurve/specroundtrip/
spawnclearance checks pass; minimum projectednativefeature spawnclearance is
308.951mm (>200mmfloor). Nativeworld waypoints are[-5.4,6.9],[-5.4,4.8],
[-5.8,2.8],[-6.3,1],[-8,.2],[-9.5,1.4],[-10.6,3]. Natural spline travel
11.906512941m, cruise0.06m/s,1.5s ramps/start1s; reference stops200.941882347s,
physical end210.945s afterquantization,42,190expected5ms rows. Initialyaw
−86.526766deg/shaft−1rad/freeheading; no online terrain-aware planner.

Route spans about5.25×6.71m, with sampled alonggrades−16.799..16.967deg and
crossgrades−19.859..16.466deg. Corridorfacetmax27.141deg/95th18.521deg and
relief329.827mm; allthree oldmoderate screens remainFAIL. Rootapproves explicitly
asstress, not a relaxed pass. Native mediumrock geometry reaches57.562mm above
DEM over~.152m ofsampledroute above1cm. This is a reasonable sizedfeature to
attempt against120mmradius, not a steppability/traction guarantee. Plannedroute
doesnot overlaplava; do not carry rejectedcandidate's lava-crossing label.

Staticdecision `protocol/root_map_review_stage02.json` binds reports/plots/spec/
sections beforephysics. Currentfixturewriterstopped. Nativephysics/reference/
controller remain unchanged; source/input/consumerfreeze, focusedcontracts,
canonicalpreflight, renderersmoke and rootphysicalGO are still required. Media
will report actual observed corridor/sectioncoverage separately from planned
sections; neither plannedgeometry nor nearestprojection proves loadedfeature
contact or uninterrupted traversal. Originalcandidate/setup failures remain.

### I-114 user scope enlarged — 2026-11-29 / superseded unrun12m plan

After viewing the12m route map, user explicitly requests a much longer scenic
trajectory through many views for a poster-session loop. Preserve accepted
12m geometry/spec, sixfixturecontracts,15runnercontracts, fiveindependent
syntheticcontracts and6003-clock reference proof as SUPERSEDED_UNRUN_PLANNING,
not a failed controller or physical experiment. No wholeprotocol freeze,
episodepreflight or physics occurred. Do not sum repeated contracts or describe
the12mroute as a completed demonstration. Earliergeometry/setup failures stay.

Newtarget~50–80m travel across≥20×30m ofnativeyard, nominal0.06m/s (~14–23min
simulation). Earlier5minute presentation cap doesnot constrain posterloop.
Proposed scenicregions: southwestplain, westernrockfield/craterflank, NW/north
plain and northcentral/NEyard. Userwants spatialvariety, not repeatedlaps or
slowingdown the same smallroute. Initial−1rad/freeheading/caps/gains unchanged.

Rootapproves a source-bound OFFLINE10cmgeometriccostmap/A* todesign a fixed
reference through those regions, then nativeSpline/waypoints and exactcorridor
checks. This helper is not an onboardplanner, new sensor or feedbackmapinput.
Planning assumptions prefer≤12deg/penalize12–20deg/avoid>25deg wherepossible,
inflate oversized>60mmaboveDEMfeatures by~150–170mm, require≥200mmspawnfeature
clearance and≤10mmfinalroute sampling. Staticassumptions are not a dynamics,
traction or continuouscollision certificate. Preservegeometry-only revisions
and resnapshot testedsource before edits; rootreviews finalroute/source/clocks/
media beforephysics. FixedA*/spline design mayneed moretravel toreachallviews;
no physicalperformance tuning or hidden retries. Superseded12m source/checks
remain in fixture/runner/evaluation supersededplanning snapshots.

Scopeamendment `protocol/design_scope_stage02.json` retains initialscope01.
Next: larger scenicroute geometry review, not launchof the12m attempt.

### I-114 scenic route proposal — 2026-11-29 / geometry-only76.6m tour

Source/assets/method/criteria bind BEFORE costmap/A* reductions in
`fixture/scenic_plan_registered_stage01`. Four focused planner contracts pass:
metric/no-diagonal-corner-cut, triangleheight/clearance, nativefacetplane and
blockedline simplification. These are geometric tests, not physical traversals
or a full repository suite. Offline10cm risk map retains nativeDEM/features;
deterministic8-neighbor A* connects the preregistered scenicregions. Controlled
geometry-onlyanchor snaps and line simplification feed existing nativeSpline.
No planner/map/perception is introduced into the robot's command loop.

`fixture/scenic_plan_stage01` closes with rawpolyline80.444m and124-knot native
splinecandidate76.612217898m, span23.631×34.900m. Nominal0.06m/s/1.5sramps imply
1278.370298296s motion, proposedphysicalend1289.375s (~21.5minsim/~10.75min2×).
Minimumspawnfeatureclearance784.227mm; featureclearances capped at1m remain
lower-bound style reports. Route traverses southwestplain/westrockfield and
craterflank/NW+northernterrain/NEplain+lavaoverlook/centralfinish. Rootviewedmap
and provided the user a preview. It meets the requested visualextent, but
exactdense nativefacet/feature corridor validation is still pending. This is
not a traversability guarantee or a physical result; no physics has started.

Poster media planning changes are fixed before outcomes: one large actualpose-
following3D view plus a full-yard2Dmap inset with planned/actualtrails, main2×
at10fps/0.2s physicalsamples; fixednormalterrainclips at20fps. Fullnativephysical
landscape context preferred. Camera follows routeorientation smoothly, never
commands robotheading. If physicaltermination is early, retain the entire
recording plus explicit5s failure/unvisited-route endcard; unavailable fixed
windows get3s unavailablecards. No future robotmovement is fabricated and no
recordedfailure is cut. Finalreference/clocks/windows/source still require
freeze, smoke/preflight and rootGO after geometry review.

### I-114 scenic smoothing rejected — 2026-11-29 / reference design before physics

Exact dense nativegeometry check of76.6mcandidate01 closes: coverage/corridor/
spawn/features pass. Sampledcorridor max22.17deg/95th12.41deg/relief~335mm;
mediumfeature maximum15mm, no lava/bigrock intersections. However, connecting
independent scenic-anchor A*legs creates short out-and-back spurs near anchors
2/6. NaturalSpline minradius6.44mm implies referencevelocity direction turning
up to533.8deg/s; another spur radius8.19mm. This is an artificial reference
problem, not a robot control outcome. FDacceleration discrepancy0.0007268m/s²
also exceeds the long-route predeclared0.0006 tolerance; FDvelocity~7.8e−5m/s
passes. Native40000point arc approximation/reference class is unchanged.

Rootrejects this smoothing BEFOREphysics and retains source/costmap/knots/
exactreports. Geometry-only revision may move the overlook anchor toward[0,16],
erase chronological A*backtracking and round globally rather than force
dead-end exactanchors. Prefer minimumcurve radius≥0.5m, require≥0.25m (~13.75
deg/s reference-direction rate at0.06m/s); this is not a robotheading command.
Revalidate exactcorridor after smoothing. Broadviews/nominalspeed/controller/
FDlimits/performancecriteria remain; no geography growth or physicaltuning.

Media setup history: fullnativeDEM display benchmark01 fails Renderer creation
because original offscreen framebuffer1280px is smaller than1560px view.
Preserve failedsource/error; display-only runtimeframebuffer sizing in stage02
leaves original model/config/physics unchanged. Fullscene firstframe/build
25.68s, medianframe0.0898s; croppedscene0.0376s. Rootviews the fullgeometry old-
pose image and selects fullnative scenery. This is an OLDI113 pose/display
benchmark, explicitly not an I114 rollout or traversal success. Newprimary/
independent certifiednearestsegment helpers pass four adversarial oracle
contracts; scope is metricsoftware, not physicalperformance or fullrepo tests.

### I-114 route design changes to native corner stops — 2026-11-29 / zero physics

Preserve scenic planning02/03 static selection failures. Enlarged550mm routing
buffers force long detours/backtracking; unrestricted or cumulatively repeated
loop erasure then removes intended scenic visits. Gaussian rounding candidates
σ=0.6/0.8/1.0m fail region-visit and hard-radius checks. Planning02 loses9–14m
of regional proximity with radii0.108–0.176m; planning03's NW→north leg grows to
51.2m and loses a region by~10m, radii0.063–0.087m. No physical outcome exists.

Root chooses the existing native PolylinePath reference: long continuous
RECORDING with smooth reference stops at corners, then acceleration along the
next straight leg. Restore170mmfeature/150mmsteep hard buffers and use corridor-
legal sparse A*waypoints. Speed0.06m/s/start1s/ramp1.5s; every leg must exceed
90mm so native ramp law is valid. Moving legs have zero curvature; reference
velocity/acceleration are zero at corners, so the earlier moving-spline radius
criterion does not apply to a stationary direction change. Robot heading remains
free and actual body rest/tracking are not guaranteed by reference stops.
Controller/observer/gains/caps/12 application criteria remain unchanged.

New source-bound proposal is59.165503m,38waypoints/37legs/36interior corners,
minimum leg500mm, span23.4×34.9m, retaining southwest/west/crater/NW/north/NE
views. Central return is omitted; finish is NEplain. Proposed reference end
1042.591719s/physicalend1052.595s (~17.5minsim/~8.77min2×),210,520rows and
210,519holds. Dense exact corridor/contract acceptance still pending here.
Independent spatial metrics will use the EXACT waypoint segments, not a sampled
spline approximation; phase-local tangent is outgoing at a stationary corner
and last-leg direction at the held goal, bound before physics.

Memory reading audits use2048 old-I113-shaped rows only. Initial cumulative
envelope11.126GB overcounts mutually exclusive phases; refined actual source-
order envelope is9.540GB at257,876rows (5.222GB structural peak plus declared
30%margin/2.5GiB runtime/64MiB compression). At the current210,520row proposal
it projects8.293GB versus last11.503GB available. Root retains unchanged native
recording code; no journal/storage/physics change is implemented. Recheck final
rowcount/availableRAM and log only known-process RSS externally; no heavyGL
rendering during physics. Both reading sources/reports and assumptions are
bound in `protocol/root_resource_review_stage01.json`, not extra simulations.

### I-114 final poster route static approval — 2026-11-29 / no physics yet

`fixture/polyline_validation_stage01` closes and root views the broadroute map
and terrainprofile. All9 mandatory geometry/reference checks pass. Finalnative
Polyline route is59.165503m over23.4×34.9m,38waypoints/37straightmoving legs/
36zero-v/a interiorreferencecorners, minimumleg0.5m. Native0.06m/s cruise,
1.5s ramps/start1s; plannedstop1042.591719s/physicalend1052.595s. Initialyaw
60.255119deg/shaft−1rad/freeheading. Expected210,520rows/210,519held5ms inputs/
1,052,595controlled1mssteps, with setup/groundsolves separate.

11,858densecenter/308,308corridor samples have maximumchord4.9984mm. Nativefacet
slope max22.1716deg/95th12.6083deg; corridorDEMrelief332.111mm. Minimumspawn
featureXYclearance784mm; mediumfeaturemax18.731mm in sampledCORRIDOR, no lava/
bigrock aboveDEM overlap. This is not a deliberate boulder/lavaclimbing test or
proof of actualfeatureloading. ALLoldmoderatescreens remainFAIL descriptively;
explicitstress label, no threshold relaxation. Six finalreferencecontracts pass
including byteexactnativePolyline parity.185FDprobes have maxvelocity2.372e−10
m/s/maxacceleration3.664e−10m/s². Repeated earlier scopes are not added.

Rootstaticdecision `protocol/root_map_review_stage04.json` binds exact reports/
spec/sections/plots beforephysics. This replaces neither the rejected/superseded
source nor their results. It is STATICapproval, not simulationGO. Native
controller/observer/gains/caps remain unchanged; updated runner/consumer
registrations, composeddisplay-only smoke, canonicalpreflight and rootphysical
GO are next. Framebuffer/metric/memory reading checks are not physical tests.

### I-114 consumers and display reviewed — 2026-11-29 / ready to freeze

Four final consumer registrations close before physics. Independent native
Polyline proof covers40,114clocks: XY/tangents byteexact, velocity≤2.78e−17m/s,
acceleration≤3.99e−17m/s², phase≤2.22e−16 versus the accepted fixture. Five
independentreference contracts, four certifiednearestsegment adversarial
contracts and four currentmedia contracts pass in distinct scopes; repeated
earlier executions overlap and are not added/fullrepo coverage. Exact waypoint
segments replace the superseded sampled-spline metricgeometry without changing
any of the12 application thresholds or the chosen controller.

Rootviews `publication/composed_smoke_stage01/poster_layout_old_pose.png`:
large fullnative3D landscape/robot, north-upwholeyard inset and readable HUD.
Redbanner explicitly states OLDI113pose/NOI114RESULT; huge diagnostic offsets
are composition only. Rootdisplayreview binds it separately before physicalGO.
Fiveproducts are fixed: complete2×/10fps/.2s tour, three20s normal20fps windows
240–260/480–500/920–940s and final10s normal20fps. Staticlandmarks control camera
view only, keeping craters/ridges behind the actual robot with2s smoothing/
15deg/s cap; free robotyaw remains unchanged. Earlyend/unavailablewindow cards
follow the prespecified policy. Planned36 referencecornerstops do not establish
actualrobot rest. Allmedia writersstop and no GL rendering runs during physics.

Finalrunner15contracts pass canonical with preserved source/input bytes; these
overlap the earlier15 superseded12m tests, not30tests. Currentresourceestimate
8.293GB versus11.660GB available leaves3.367GB headroom; original recorder and
its three nestedcommand/truth/heldstep ASTs remain unchanged. No journal is
implemented. Wholefreeze andone canonical jobpreflight are next; no physical
launch/result is asserted here. Userowneduntrackedfirmware is untouched.

### I-114 prephysics closure and launch — 2026-11-29 / one continuous attempt

Wholeprotocol `protocol/frozen_stage01/protocol.json` SHA
`a9f19c3bc3ab4577d26ef6c51c3ce7f8ba280f4e45ddf126184d809d6b3cc729`
closes with192source-file/233input bindings, exact final source snapshot and
fourconsumer registrations. Counts are filebindings, not coverage/test totals;
older rejected/superseded sources are historical data at preserved paths.
One canonical preflight exits0/empty stderr. Root independently rehashes every
binding; finalcaps/params/route/start match staticapproval. Current scoped tests
are fixture6, runner15, independentreference5, exactKD4 and media5; repeated
earlier stages overlap and are not added or called the fullrepository suite.
No newphysical paritylead; the6501-row reference reconstruction is software
evidence only. The earlier I109/I113 physicalall50 reproduction remains intact.

RootGO `protocol/root_go_stage01.json` SHA
`93bc438212c4073b610ab27c5d23743af636a193d6441a43d24a5990e17704cd`
releases one mars_long_N to the durable serial launcher. MonitorPID486033;
launchrecords `runner/coordinator_launches/1796006898973056927/` are outside
campaignseal. Source/consumerwriters stopped, no heavyGL duringphysics.
Fixedhorizon1052.595s/210,520rows/210,519holds/1,052,595controlled1mssteps are
planned, not yet achieved; setupsolves are separate. Nativecontroller/observer/
gain/default/limits remain unchanged. Actualcompletion/performance/media are
pending. Preserve any scientificfailure or setup/interruption; no automatic
retry, overwrite, reference reanchor or outcome-based tuning.

### I-114 physical episode closed — 2026-11-29 / one full continuous tour

The sole authorized mars_long_N reaches1052.5949999997654s/210,520rows without
physicalfailure; actualchild and coordinator exits0, cleanup and campaignseal
close. Frozen closureaudit exits0/PASS: original50precision fields,210,519actual
5ms heldcommands and1,052,595controlled1mssteps, nativecommand/previousinput/
truthclock/one-observer/zeroheading ledgers, originaldesign0.3/live0.6/cache and
all192source/233input bindings remain valid/unchanged.655sealed/bound files
verify. Step counts follow heldledgers and the frozen5×1ms implementation;
there is no full1ms force trace and setupsolves are separate. No second physical
attempt or controller/source/default change occurred.

CanonicalPython3.12.16/NumPy1.26.4/MuJoCo3.16.0, Gazebo8.10.0/physics7.5.0/
DART6.19.5. Read-only known-PID monitor closes after observedchild0 with58samples,
sampled peakRSS7.330GB/minavailable4.581GB/swap0. The monitor's own OSexit was
not supervised, so its published report is not a claimed logger exitcode.
Actual physical/coordinator exits ARE recorded. No GL ran duringphysics.
Evidence `runner/closure_audit_stage01/report.json` and closedprocess receipts;
completion is not yet a statement that all application gates pass.

### I-114 analyzed — 2026-11-29 / broad coverage and goal settling, harsh transients

Primary/independent integrity pass;222selected scalars/24signal arrays agree
(maxscalar1.42e−14/maxseries1.78e−15). Allfive plannedregions have recorded
near-end samples.5cm arc-bin coverage within15cm is100/100/99.63/99.66/100%,
whole99.8569%. This is descriptive nearest-segment spatialcoverage, not a proof
of uninterrupted/trulyloaded rock/lava contacts. Full actualtrail/clock remain.

The episode passes7/12 fixed checks. MovinggeometricRMS34.080mm andtimedRMS
47.501mm pass. Final2s goalmax0.158824mm, XYspeedmax0.050236mm/s, absolutebody
tilt4.044deg, nativeuperrormax0.000779deg and FULLangularmax0.011732rad/s
(0.672deg/s) meet the establishedarrival/balance/rotation tolerance. This is
not exactly zero spin. Physicalcompletion/no fall and both finalchecks pass.

Five failures remain: spatialpeak405.338mm (limit150), fulltimedpeak416.871mm
(250), nativeup-targetpeak15.377deg (10), XYspeedpeak1.174872m/s (0.5),50ms3D
accelerationpeak17.738662m/s² (8). Absolutebodytiltpeak21.219deg staysbelow25;
nativeupRMS1.026deg staysbelow3. Burst peaks around607.63–607.80s; theplanned
NWregioncorner is607.665s, timederrorpeak608.295s andspatialpeak617.800s. These
are timing associations, not proof that the corner, belt, observer or terrain
uniquely causes the event. No tuning/fix is claimed from this single run.

Root retains allfive frozenvideos and authorizes an additional POSTHOCnormal
600–630s diagnosticclip toshow the worsttransient/departure honestly. It is
selected after outcomes, separately source/plan-bound before its ownreading;
not a predeclared favorable comparison, newphysics or modifiedmetric/gate.
Keep frozen192/233 untouched. Allactualmotion and failures stay in mainmovie;
fiveoriginalproducts are unchanged. Evidence `evaluation/completed_stage01`,
`verification/completed_stage01`, `verification/comparison_stage01` andsection
coverage. Fullnativeposter movie/normalclips/PDF are now rendering.

### I-114 media closed — 2026-11-29 / poster delivery, unchanged baseline

All six MP4 products close with observed process exit0 and full decode. The
main film contains5264 recorded-pose frames plus50 endcard frames:531.4s at2×
(8min51.4s), showing the full1052.595s episode. Four fixed normal-speed clips
and the separately registered posthoc600–630s diagnostic accompany it. The
7319 encoded frames across overlapping products are media QA, not additional
experiments or independent physical states. All five original products and
their preregistered windows remain unchanged.

Root directly reviews actual encoded start/midroute/worst-departure/terminal/
endcard frames, all four fixed clips and posthoc burst/departure frames. Robot,
native scenery, map inset and failure labels are readable. The entire recorded
motion remains; no physical rerun, smoothing of robot motion or continuation
is used. Full-native geometry is display-only, and recorded Gazebo poses drive
the visualization without display dynamics.

The final three-page PDF02 qualifies wording only:7/12 rather than a bare false,
explicit offline costmap/A* reference design and a complete-run plot heading.
Numbers, axes, gates and PDF01 remain unchanged/preserved. Root reviews actual
PDF02 rasters; page3 is pixel-identical to reviewed PDF01. Later PDF/read/QA,
encoded-frame extraction and posthoc wrappers are recorded outside the frozen
192-source physical protocol, with their own source/runtime/registration.
Final publication QA/manifest, root visual receipt, compact/exact-source/raw
archives and a portable media ZIP close the delivery; completion is separate
from the five failed peak criteria. Retain native control and the broad-tour
demonstration, with no claim of a controller improvement or general robustness.

Preservation setup first stops during prevalidation, before any compact/archive
output: the final manifest also binds actual-exit audit receipts outside the
study BASE, while the prepared resolver allowed only inside-BASE files. Exact
failed helpers, error and correction are preserved. The later resolver admits
only verified repository-relative audit files; video/PDF payloads must still
reside inside BASE. Corrected preservation passes validation without changes to
the experiment, physical source, scoring, media or outside-reading evidence.

Corrected curation closes with396 compact files/17,056,564 bytes,452 verified
source/metadata archive members (1,187,844 bytes, SHA256
`31473a95bea106ee0d8df7bd7dae5175cca4a0a132992cc8b256364a03422075`),
and3,628 verified raw members (869,962,496 bytes, SHA256
`85fbbd78cda4f340e62bbfce4d18f09f1e54936e14f82e4ac00550888019cd62`).
All original study and bound input bytes remain unchanged;53 later reading/QA
files are explicitly preserved outside the physical preregistration. These are
archive inventories, not tests. Dense raw/video files stay local, with the
named portable presentation ZIP for sharing and the compact evidence in Git.

Evidence: `results/mars_long_demonstration_20261129/publication/` final_manifest,
qa_stage01 and root_review_stage01; late source/read registrations under
`results/mars_long_demonstration_reading_20261129/`; tracked study index
[I-114 route, results and media](docs/iterations/2026-11-29/mars-long-demonstration/README.md).

### I-115 — 2026-11-30 / contact-view companion authorized, proposed

Question: can an underside panel beside the I-114 Mars demonstration make the
actual simulated contact, observer estimate and existing contact preview easy
to compare? The user requests replacing the map with this close view as a
poster-session aid. This is post-record visualization, with zero new physics
and no controller, estimator, gains or operating-limit changes.

Reuse the closed I-114 native LQR/momentum-observer/contact-feedforward episode:
59.1655m, shaft−1rad, initialyaw60.2551deg/freeheading,0.6m/s live belts with
original0.3m/s design templates and torque limits. Its Gazebo Harmonic/DART
recording and7/12 application result remain unchanged. Preserve all earlier
movies, archives and scientific claims.

Proposed products are the full2×531.4s companion and a1×600–630s contact clip
of the already identified correction window, explicitly selected after outcomes.
Keep the original left3D scene pixels, replace the right map with a close
underside view and update the legend/outcome card. Audit saved field frames,
timing and validity first. Actual markers must represent saved last-solve
loaded-patch means; observer markers are inferred equivalent points. The native
preview is at most120ms constant-velocity geometry on the estimated local plane,
not a dynamic or terrain-aware forecast. Reconstructed positions, missing data,
multi-patch means and future-pose coordinates must be labeled honestly.

Implementation, smoke review, exact transforms, encoding and media QA remain
pending. Bind new source/config and reused inputs before computation, preserve
any setup correction, and retain compact audit/stills/source under the new dated
study. Evidence: `results/mars_contact_companion_20261130/protocol/design_scope_stage01.json`.

### I-115 field/frame audit — 2026-11-30 / reconstructed preview, zero physics

The saved-data audit closes for5,714 unique display rows: the union of the full
movie and normal diagnostic schedules. It scans all210,520 saved control rows
for plane-history validity. Inferred records are nonempty throughout, so the
native estimated plane updates every row; saved fork contact load is zero.
Truth glyphs use saved pressure-weighted drive-patch means with a documented
0.05N family-sum display cutoff; individual collision points are not available.

The preview positions were not logged. Offline native kinematics reconstructs
each of four virtual spherical supports at its own first-exposed or best-margin
time within120ms. Its adaptive sample-time selector agrees exactly with direct
band geometry; preparation weights match saved values within1.78e−15. Saved
observer-wrench reconstruction matches LOGGED inferred loads/points exactly;
this is reconstruction parity, not zero error relative to simulator truth.
Future-to-current patch mapping roundtrip error is≤3.56e−15m, radius/band
checks pass, and exposed candidates stay in the same patch band. No future
truth, terrain map, observer update or dynamics step enters reconstruction.

Geometry-only display stage01 passes six focused checks. Its source/report are
preserved before a later camera-averaging and visual-group correction. Final
stage02 passes seven checks (the earlier six overlap), including native raster
projection within0.08pixel and hiding the original diagnostic collision geoms.
No outcome arrays enter those geometry checks. Outcome smoke01 then identifies
low-contrast underside text; smoke02 corrects text contrast and uses the actual
terminal state in its endcard layout. Both earlier layouts remain preserved.

A root reading finds914 sampled row/patch pairs with preparation>1e−12 but
predicted_exposed=false, out of1,098 positive-preparation pairs. These are
sampled display pairs, not independent events or all5ms states. Thus an
exposed-only gold marker would hide much native near-edge preparation. Before
full encoding, revise the display: solid gold for exposed candidates, dashed
gold for active near-edge candidates explicitly NOT exposed. Use current patch
POSE wording because such virtual points can lie outside the exposed patch.
Keep the audited payload/native algorithm unchanged. Also align table headers
with their value columns. Revised smoke/full encoding remain pending.

Evidence: `results/mars_contact_companion_20261130/audit/derived_stage01/`,
`media/geometry_contracts_stage01/`, `media/geometry_contracts_stage02/`,
`publication/smoke_stage01/`, `publication/smoke_stage02/` and
`protocol/render_selection_qualification_stage01.json`.

### I-115 final layout approved — 2026-11-30 / encoding, no new experiment

Root directly reviews smoke04 at607.6s, an active near-edge frame at6.2s, its
600px panel crop and the actual terminal-state outcome card. Headers, table
anchors, axis orientation, contrast, solid/dashed markers and map removal pass.
The left recorded3D region is pixel-identical as compositor INPUT; the final
H264 re-encode is lossy and is not claimed bitwise identical to the old movie.
Tiny patch labels may overlap at coincident glyphs; the table supplies identity,
load, time and exposure state without moving the actual marker centres.

At6.2s, beltA preparation0.64/120ms is shown as dashed/EDGE while shellA has an
exposed30ms candidate. At607.6s, truth supports beltA14.48N and the observer
assigns shellA17.31N despite only1.47mm equivalent-point separation. This is a
single recorded example of point accuracy versus drive assignment, not proof
of the cause of the later motion burst. Preview candidates are reconstructed,
mapped virtual supports, not logged or guaranteed future loaded contacts.

Preserve smoke/source01–04: text contrast, near-edge visibility, table anchors
and current-patch-POSE wording were revised before production. RootGO
`protocol/root_media_go_stage01.json` authorizes only the full5314frame2× and
601frame1×600–630s products. Initial worker CLI invocations exit1 during setup,
before either renderer starts, because a provenance helper requires absolute
paths. Preserve both setup receipts/source; correct only the invocation paths
under the same GO. Frozen renderer04, audit payload and I-114 are unchanged.
Full encoding/decode/encoded-frame review and final preservation remain pending.

### I-115 normal clip reviewed — 2026-11-30 / full companion closing

The normal600–630s companion closes with observed worker exit0 and601frames
(30.05s at20fps). Root directly reviews encoded607.6s and617.8s frames:
truth/observer/preview marks, load table, map removal and explicit posthoc
label remain legible. At617.8s the recorded departure remains405.3mm while
the current shellB assignment agrees and point-centre separation is0.10mm;
this is another observation, not causal isolation or a new recovery trial.

Independent renderer04 review verifies all5314 full/601normal frame mappings,
saved preparation weights,0.05N masks and current-root transforms at selected
states (≤2.20e−15m). It confirms encoded607.6s table values, the6.2s dashed
EDGE state and terminal-unheld caption. The helper's first list-versus-dict
metadata assumption fails during prevalidation, before payload reads; preserve
the failed source/error and corrected later review. No renderer/audit/old
source or scientific result changes. Full encode/all-frame decode and final
media/old-input preservation are still pending here.

Evidence: `publication/normal_diagnostic_stage01/`,
`publication/normal_encoded_review_stage01/` and `verification/report.json`
under `results/mars_contact_companion_20261130/`.

### I-115 videos closed — 2026-11-30 / display QA and preservation

Both production workers and the final media QA exit0. The full movie has
5314frames/531.4s at10fps (5264recorded poses plus50outcome-card frames); the
normal clip has601frames/30.05s at20fps. All5915encoded frames decode. Frame
counts describe two overlapping views of one old episode; the derived union
contains5714unique source rows, not additional physics or accuracy tests.
Every motion-frame compositor asserts exact reuse of the original decoded
left scene. Selected lossy-output ROI MAE is1.279–1.604intensity levels; final
encoded pixel identity is not claimed. Root reviews actual encoded full6.2s,
terminal and endcard plus normal607.6/617.8s, with no reencode requested.

Final manifest closes with both MP4s, audit/preview qualifications, source/setup
history, representative encoded stills and root review. Root checks the entire
previous I-114 preservation inventory:3450BASEfiles,95externalinputs,30older
preservation files and53later reading files remain byte-exact with the same
old BASE file set. Its full raw/presentation/source archives also match their
old hashes. New current teaching notes evolve separately; sealed old evidence
does not change.

New preservation helper compatibility is qualified against the actual final
bindings before copying: accept repository-relative path/bytes/SHA metadata
and both list/dict registrations without changing original reports. Preserve
earlier prepared helper versions. RootGO authorizes compact new audit/config/
source/stills preservation; dense derived points stay local/in the fresh
presentation ZIP. Packaging and repository push remain pending here.

Evidence: `publication/final_manifest.json`, `publication/qa_stage01/`,
`publication/root_encoded_review_stage01/report.json`,
`protocol/old_I114_invariance_stage01.json` and
`protocol/root_curation_go_stage01.json` under the I-115 study.

### I-115 compact evidence preserved — 2026-11-30 / media-only delivery

The prepared helper verifies actual path/bytes/SHA descriptors and list/dict
registrations before copying:143 final manifest bindings and229 merged reused
bindings, including both old source MP4s. Compact preservation closes with132
files/9,229,968bytes and eight selected stills (seven actual encoded frames and
one initial layout). The33duplicate/unselected PNGs remain original/local;
all layout/source/setup reports remain. New-source/configuration archive has57
verified members,94,799bytes, SHA256
`f64205a8f9b7493576ac249d58d791937c3da50e290168a7c0edaa21b1095cac`.
All selected and reused bytes remain unchanged; three older I-114 archives are
protected. These are archive inventories, not new tests or physical episodes.
The6.18MB derived payload stays outside Git and is included only in the fresh
portable video bundle. Final notes, ZIP/member verification and push follow.

### I-116 — 2026-12-01 / poster control analysis, proposed

Question or hypothesis: Can the demonstration-heavy poster results be replaced
by quantitative evidence about native feedback stability, contact estimation
and the 120 ms geometric preview, grounded in the supplied control lectures?
Change and parameter values: No controller or estimator changes proposed.
Analyze existing local LQR designs and saved I-114/I-115 evidence; compare
future-contact predictions with a persistence baseline where time-aligned
truth is available. Develop a separately labeled nonlinear recovery-study
protocol; a local linear certificate is not a nonlinear region of attraction.
Baseline campaign / source revision: repository
`731ee3ed2c37a1652cd4a0368544d6deb242c33e`; original I-114 native N Mars
recording and I-115 derived contact display, with design-source details to be
recorded by each analysis. Lecture archive is user-provided reference content.
Simulator, model, measurements, routes, initial conditions: I-114 uses Gazebo
Harmonic/DART, native LQR/momentum observer/inferred contacts/120 ms geometric
preparation, shaft -1 rad, yaw 60.2551 deg, 0.06 m/s route cruise, 0.6 m/s live
belt cap and original 0.3 m/s gain-design templates. Local LQR analysis uses
the explicitly identified MuJoCo design model, not a Gazebo stability proof.
Experiment and acceptance criteria: Saved-data and algebraic analysis only;
no new physical rollouts. Report masks, sample counts, time convention,
full-state neutral modes, model limitations and comparison baseline. Validate
numerical reductions and exported plots; preserve unsuccessful analysis stages.
Observed outcome: Initial environment discovery found no `unzip` or unqualified
`python` executable; use Python 3 zipfile and the existing virtual environment.
No simulation or analysis dataset was modified by those setup failures.
What this establishes and what remains uncertain: Work is proposed/in progress;
existing route completion and acceptance outcomes remain unchanged.
Decision and next hypothesis: Prepare three control-focused poster panels;
use recovery-region language only if supported by a dedicated nonlinear study.
Evidence: forthcoming compact report, figures, exact analysis sources and
reproduction commands under
`docs/iterations/2026-12-01/poster-control-analysis/`.

### I-116 — 2026-12-01 / analyzed and retained for poster

Question or hypothesis: Replace route footage as the main results evidence
with native controller, estimator and preview analysis informed by the user's
lectures. Determine what stability and anticipation claims are supportable.
Change and parameter values: No controller/default changes. Implemented
`scripts/analyze-poster-lqr.py`, `scripts/verify-poster-lqr.py`,
`scripts/analyze-poster-contact.py` and `scripts/build-poster-control-panel.py`.
Preserved executed source before every revision. The final results-column PDF,
editable SVG and PNG are in `poster/revision03/`; final contact artifacts are
in `contact/revision04/` under the compact I-116 directory below.
Baseline campaign / source revision or hashes: unchanged
`731ee3ed2c37a1652cd4a0368544d6deb242c33e`, exact I-114 flat gain cache and
model/source hashes, full I-114 precision recording and I-115 preview payload.
Registration reports bind all original inputs. Original I-114/I-115 reports,
rollouts and videos are not replaced. Lectures are reference content only.
Simulator, model, measurements, routes, initial conditions: local designs use
MuJoCo3.16.0 analytic-clipped flat contact, epsilon1e-5, 5ms controller interval,
original torque bounds1.5/.6/.6Nm and belt design bounds.3/.3m/s. Saved physical
Mars run is Gazebo Harmonic/DART native N with ideal state, momentum observer,
inferred contacts, <=120ms CV/local-plane geometry, live belts.6m/s, original
gains, shaft-1rad/yaw60.2551deg/freeheading,59.1655m fixedroute at.06m/s cruise.
Experiment and acceptance criteria: completed algebraic/local-model and
posthoc recorded-data analyses; zero new Gazebo episodes. No prospective
controller-improvement gate. Check cached-source/gain parity, reduced discrete
Lyapunov identity, actuator feasibility and actual frozen-feedback error map;
compare current estimator with saved solver truth, and future geometry with
persistence at each native selected horizon. Preserve thresholds/time masks.
Observed outcome:80 retained library operating points (87historical attempts,
7rejections retained) reproduce gains bit-for-bit. One separate-1rad anchor
linearization also runs. Reachable ranks12–13, reduced spectral radii
.9960678–.9964436/5ms, Lyapunov relative Frobenius residual<=1.29e-13. Full
cached models retain3–4neutral modes. The separately frozen implemented-feedback
branch has5neutral modes and no eigenvalue magnitude>1.00001 at these points;
this is not a full observer/controller/plant Jacobian.

Across210520old5ms rows,210013both-loaded rows at.05N give equivalent-point
RMSE2.1097mm/p954.0191mm and dominant-family agreement98.808%. Within+/-120ms
physical-label-change windows, five-class agreement is92.839%/42035rows.
All507thresholded physical low-load rows remain estimated loaded; these are
solver-load gaps, not certified airborne episodes. Full five-class counts,
per-family load errors and1N sensitivity are preserved.

Preview uses5263nonterminal origins at200ms spacing, excluding the separately
oversampled diagnostic excerpt, yielding21052patch/horizon queries. Selected
horizons are7.5–120ms; nearest5ms future truth alignment error<=2.5ms. Among
15669currently physically unloaded queries,282are future positives. Future
geometry detects122with68falsepositives (recall43.26%,precision64.21%); current
geometry detects27with22falsepositives; current inferred-load persistence
finds151with233falsepositives. This is a tradeoff, not uniform superiority.
Supplemental saved PREP weights precede980/1173qualified onsets; median earliest
positive sample within the bounded120ms window is95ms before onset, not an
estimate of first warning time. No causal tracking benefit is established.

Regressions/setup corrections: no new controller or physical failure trial.
Initial environment discovery lacked unzip/python; Python3/zipfile and the
existing venv supplied them. PDF text extraction used a temporary pypdf install.
Controller discovery corrected a nonexistent configs/ path. Exploratory precision
calculation had a zero-denominator warning; saved source emits null. Preserve
first contact source/figure, revision02terminal-count caption correction,
revision03false-positive annotations and revision04data-driven annotations.
An explicit nearest-sample tie rule in saved analysis differs by one query from
initial exploratory console rounding; exploratory counts are not final evidence.
Poster layout01had legend/header/caption crowding; revision02corrects it,
revision03defines notation/dominant-family labels and scopes remaining claims.
No numerical result changes across those poster layout revisions.
What this establishes and what remains uncertain: useful local LQR and observed
contact/anticipation results, not nonlinear ROA, switched stability, robust
sensor-noise performance, hardware evidence or preview-caused improvement.
Input-admissible ellipsoids are reduced linear projections, not initial-state
recovery slices. Queries/checks are correlated uses of one historical episode;
no overlap is counted as extra physical experiments or full repository tests.
Decision and next hypothesis: retain native N and use the new three-panel
results column. Proposed finite-time Gazebo tilt/tilt-rate recovery study and
matched preview-on/off study remain unimplemented/unrun. Original I-114
completion and7/12application outcome remain unchanged.
Evidence: [analysis and final poster](docs/iterations/2026-12-01/poster-control-analysis/README.md),
[dated presentation notes](docs/iterations/2026-12-01/README.md),
[lecture/page mapping](docs/iterations/2026-12-01/poster-control-analysis/lecture_mapping.md),
[controller report/source/verification](docs/iterations/2026-12-01/poster-control-analysis/controller/README.md),
[contact report/source/verification](docs/iterations/2026-12-01/poster-control-analysis/contact/README.md),
[proposed recovery protocol](docs/iterations/2026-12-01/poster-control-analysis/recovery_study_protocol.md).
Commands in these READMEs use fresh output paths. Large original recordings
stay local at their registered paths. Independent arithmetic, field/source
bindings, final figure review, local links and PDF export checks pass; those
are analysis/delivery checks, not a new full repository suite.

### I-117 — 2026-12-01 / empirical recovery region, proposed

Question or hypothesis: The user asks for plain explanations of I-116 and
requests trying to obtain the controller's region of attraction. Measure which
initial tilts and angular rates the unchanged native controller recovers from.
Change and parameter values: Implement a dedicated stationary-reference
Gazebo/DART recovery campaign; no controller change. Fix the controller's
ordinary-pose/shaft-row anchor at -1rad for every trial (the I-114 choice),
while varying physical shellA .3rad/shellB -1rad/beltA pi/2/beltB -1.6rad starts.
This resolves ambiguity in the earlier I-116 proposal before any new physics.
Use level infinite-plane ground for a clean hold experiment; disclose this
change from the moving Mars demonstration and any previous mesh-ground test.
Keep original .3m/s design gain templates and .6m/s live belt limits.
Baseline campaign/source: I-114 native N, I-116 saved local design cache,
repository731ee3ed2c37a1652cd4a0368544d6deb242c33e; current uncommitted I-116
analysis sources already preserved in that iteration. I-117 runner/config/source
will be frozen before physical trials, with setup revisions retained.
Simulator/model/measurements: Gazebo Harmonic/DART, ideal simulator position
and velocity supplied through collision-free StateMirror, native momentum
observer/inferred contacts, 120ms geometry preview, 5ms control/1ms physics.
Simulator contact truth is evaluation only. Initial root XY/reference fixed
at zero, nominal cached quaternion perturbed by Rnom*Ry(pitch)*Rx(roll), joint
phases held at selected support pose. Initial body roll-rate is qvel[3].
Replace cached compressed height with validated physical tangent height;
record requested versus post-reset state and initial geometric/loaded support.
Experiment/acceptance: Four nominal10s holds first. For verified nominal
families, 9x9roll/pitch grid[-8,8]deg step2, all rateszero,10s horizon; optionally
shellA/beltA9x9roll/roll-rate grids[-40,40]deg/s step10. Full planned unique count
is468when18overlapping zero-rate trials are exactly reused. Final2s must remain
below.5deg upright tilt,20mmXYgoal,20mm/sXYspeed,.05rad/sfullangularspeed and
have no physical fall. Separate settled, upright/unsettled, fallen and invalid;
show unrun cells. No interpolation or certified domain-wide boundary.
Observed outcome: Implementation/review in progress; no physics at this entry.
What remains uncertain: Finite-time sampled recovery is not a mathematical
nonlinear ROA certificate, and no robustness/noise/terrain extension is implied.
Decision: Run reviewed nominal checks, then the declared grid where meaningful;
preserve failures and do not retune controller to make the map favorable.
Evidence: forthcoming compact study at
`docs/iterations/2026-12-01/recovery-region/` and raw recordings at
`results/recovery_region_20261201/`.

### I-117 nominal holds verified — 2026-12-01 / tilt grid running

The frozen runner prepares468unique initial states. Independent static geometry
checks verify all324tilt states at rootheight120mm: minimum rim clearance.328mm,
minimum fork clearance97.245mm; rate slices reuse these poses. No nominal height
compression or startup settling is hidden. The fixed pre-run stop rule is
fork/platform contact OR tilt>70deg; numerical errors remain invalid, and
there is no1m tracking-distance abort.

Four fresh10s Gazebo/DART nominal holds finish exit0 and satisfy allfinal2s
gates. Each contains2001rows/401final-window rows. Independent raw-data checks
verify fixed-1radanchor,.6livebeltcaps,.3designcache, requested/returned starts,
body/world angular mapping, no true-contact input to the observer, inputhistory
and finalcriteria. Native1usreset perturbations are logged. Mamba reports a
transient process-lock warning during concurrent startup, then allfour workers
proceed; no retry or episode failure occurred. Nominal checks are the fourzero
cells of the tilt grid and will be reused, not counted again.

The remaining320tilt cases now run in eight independent fresh processes at a
time, with fixed10s horizons and original parameters. The rate grid remains
unrun until the tilt results are reviewed. Physical failures will be retained;
no controller tuning is authorized by a favorable or unfavorable map.
Evidence: `results/recovery_region_20261201/candidate_prepare_stage01/`,
`docs/iterations/2026-12-01/recovery-region/initialization_review_stage01/`,
`docs/iterations/2026-12-01/recovery-region/nominal_verification_stage01/`.

### I-117 setup crash retained — 2026-12-01 / continuation without replacement

The tilt coordinator stops on exit139 for shellA roll0/pitch-8deg. Forty-four
other nominal/tilt cases have valid completed records (33settled,11upright/
unsettled). Inspection corrects an initial mistaken inference: the failed case
has registration and flat/Gazebo workspace, but NO initialized-state receipt,
mirror or trajectory. Thus no controlled release is verified for that attempt.
The initial external-process metadata incorrectly said initialized=true;
its original bytes are retained with a separately documented correction.

An isolated fresh diagnostic using identical runner/case/settings completes
10s/2001rows, upright/unsettled: final2s max tilt3.9788deg, goal20.422mm,
XYspeed.000183mm/s and fullangular.004481rad/s. This does not isolate the native
setup crash's cause or replace the original invalid cell. It is one separate
diagnostic episode. There is no evidence of a repeatable controller-driven crash.

Resume the remaining untouched tilt cases with exactly the frozen worker and
controller. Completed cases are reused only after hash checks; the original
invalid case is explicitly skipped, without retry or overwrite. A new preserved
launcher stage enables Python fault traces and stops for review after three
additional native crashes, or immediately for a non-native worker error. Earlier
launcher/source/exit records remain. This changes orchestration, not physics
settings or control. Rate trials remain deferred until tilt review.
Evidence: oldbatch_tilt, newbatch_tilt_resume01 and the failedcase metadata under
`results/recovery_region_20261201/candidate_prepare_stage01/`; diagnostic data
under `results/recovery_region_20261201/diagnostic_crash_stage01/`; compact
`docs/iterations/2026-12-01/recovery-region/crash-diagnostic-stage01/`.

### I-117 tilt map closed — 2026-12-01 / rate slice running

All324declared tilt cells have a first-attempt outcome:321complete10s histories,
299task/body-settled,22upright-unsettled,zero observed falls,3invalidsetup cells.
Byinitialsupport: shellA58settled/22unsettled/1invalid; shellB80/0/1;
beltA80/0/1; beltB81/0/0. Every unsettled case failstilt;12alsofailgoalposition,
8speed and8fullangularspeed (overlapping criteria, not extra trials).

All321completed records independently pass initialization/frame/clock/input and
metric reductions. Maximum summarymetric disagreement is5.20e-9degrees;
physical-window classification agrees throughout. The three invalid cells are
native startup faults with no initialized-state receipt/trajectory. The lasttwo
fault traces identify Server(config) before requested-state/mirror/controller
setup; the firstexactnativefaultsite remainsunknown. Preserveall3cells. The
one separately recorded diagnostic of the firstcell remains upright/unsettled
and is not substituted into this first-attempt matrix.

This is evidence of support-dependent finite-time recovery, not a smooth or
certified ROA boundary. For shellB/belts, no non-settling boundary was found
among valid tested starts; invalidholes do not establish physical recoverylimits.
Keep native. Tilt results justify the alreadydeclared rate slice:144new unique
roll/rate starts on shellA/beltA now run, reusing18zero-rate cases exactly.
No criteria, gains, caps, initialization or horizon change. Rate trials remain
pending here; do not add162gridpositions to324as separate episodes.
Evidence: compact `analysis/tilt_stage03/` and
`tilt_verification_stage03/` under
`docs/iterations/2026-12-01/recovery-region/`, frozen primarycampaign/rawdata and
new `batch_rate/` under `results/recovery_region_20261201/candidate_prepare_stage01/`.

### I-117 rate startup validation corrected — 2026-12-01 / pilots running

The original rate launcher stops after eight shell-A roll−8deg starts at
nonzero rates±10/20/30/40deg/s fail a pre-control initialization assertion.
All eight contain zero controlled samples: they are setup-validation failures,
not recovery failures. The native1µsreset changes an internal shell speed by
1.014–1.044e−3rad/s, slightly exceeding the old mixed-unit maximum-qvel-error
threshold. Actual linear-velocity error norms are1.309–1.617e−5m/s and body
angular-velocity error norms5.840–8.096e−5rad/s. These observed small reset
deltas motivated a units-aware check; no controller trial informed the change.

Preserve the eight original errors, launches/exits and exact before/after
runner sources. A separately prepared rate_stage02 uses linear-error norm
<1e−4m/s, body-angular-error norm<2e−4rad/s, and maximum internal-joint error
<.002rad/s. Independent review accepts these as initialization-fidelity gates.
The physical reset, cases, controller, input limits, dynamics, 10s horizon and
recovery criteria are unchanged. Both requested and actual starts remain saved.
The case manifests are byte-identical; scientific protocol and native-source,
model/plugin bindings are unchanged. Only runner validation/logging changes.

Two extreme±40deg/s pilots precede the remaining nonzero-rate batch. They will
be included in the144new unique rate starts, not counted separately. Eighteen
zero-rate points reuse the original tilt episodes exactly. Composite analysis
will bind each case to its actual source/protocol; it will not copy later data
into the old campaign or replace the three original tilt startup failures.
Evidence: [validation-only diff and preserved failures](docs/iterations/2026-12-01/recovery-region/rate-reset-validation-stage02/revision_report.json),
new frozen `results/recovery_region_20261201/rate_prepare_stage02/`, and
[composite preflight](docs/iterations/2026-12-01/recovery-region/analysis/overlay_preflight_stage04/report.json).

### I-117 completed and analyzed — 2026-12-01 / empirical body-task recovery map retained

Question/hypothesis: Determine which sampled initial leans and tipping speeds
the unchanged native N controller brings back near upright and its stationary
position target. A finite-time nonlinear simulation sweep complements I-116's
local linear checks; it does not convert them into a nonlinear ROA certificate.
Change: No controller, estimator, gain, actuator-limit or physical-reset change.
The only worker revision is the previously recorded unit-specific startup
validation. Original and revised frozen sources/protocols remain separate.
Comparison conditions: Gazebo Harmonic8.10/DART6.19.5 ODE, infinite flat plane,
g=9.81m/s², ideal simulator motion measurements through StateMirror, native
observer/preview, fixed−1rad ordinary anchor, four declared physical support
poses, stationary XYzero, 1ms physics/5mscontrol,10s horizon. Original I-114
cache and .3m/s design/.6m/s livebelt limits remain fixed. The final2s gate is
strictly tilt<.5deg, XYgoal<20mm, XYspeed<20mm/s, fullbodyangularspeed<.05rad/s,
with no physical fall. Internal joint speeds and heading are not new gates.

Observed completion versus acceptance: The selected composite has468unique
starts. Of465valid full10s histories,443meet allgates and22remain upright but
unsettled; no controlled episode falls. Three original native startup faults
remain invalid. The324tilt cells comprise299settled,22unsettled,3invalid; by
support shellA58/22/1, shellB80/0/1, beltA80/0/1, beltB81/0/0. All144new
nonzero-rate episodes settle,72perinitialsupport. The162rate-viewpositions
include18exactly reused zero-rate episodes, so they are not162new trials.
The two corrected-rate pilots are among144, not an extra count. Eight old
pre-control rate-validation failures remain historical setup attempts; their
later requested AND actual starts are bit-exact. One separate diagnostic
controlled episode remains excluded from the465primary histories.

Evidence/verification: Independent audit of all465primary histories passes
source/input bindings, requested versus returned starts, body/world frames,
5msclock, heldinput/clipping and final-window arithmetic/classifications.
Actual reset-error maxima are2.07637e−5m/s linear norm,1.14619e−4rad/s body
angular norm,1.05817e−3rad/s internaljoint max and3.49032e−7qposcomponent.
The final analyzer independently agrees with every recorded classification.
Worst final2s metrics across144newrate episodes are tilt.005981deg,
goal1.13157mm, XYspeed.395828mm/s, bodyangular.0256749rad/s. These successful
rate numbers do not replace the unsuccessful tilt cases. Syntax checks,
figure review, local links, source/hash and archive checks are delivery
verification, not a claim to have run the full repository test suite.

Learning/limitation: Initial direction and support matter. At shellA, swapping
roll−4/pitch−2deg to roll−2/pitch−4deg preserves about4.47deg totalinitialtilt,
but the latter misses the10s gates with1.17degtilt/26.3mmgoalerror. This is a
posthoc descriptive example, not a causal isolation experiment. No outer
boundary is found in the successful sampled roll/rate slice or valid shellB/
belt tilt slices. Invalid holes do not measure physical recovery limits;
unsettled at10s does not prove failure to converge at every later time.
Internal wheel rotation can persist while the body/task gate passes. The
experiment fixes observer-reset memory and other initialstates, assumes
ideal sensing and the existing model, and does not establish roughterrain,
Marsgravity, arbitraryobservererror or fullstate asymptotic stability.

Decision: Retain native N and present sampled finite-time body/task recovery
maps plus both successful and unsuccessful trajectories. No interpolation,
filled certified boundary or single maximumsafeangle claim. Update the dated
presentation notes. I-114 completion/7of12applicationchecks and I-116's
separate estimator/preview results remain unchanged. A proof over allstates
of a nonlinear attraction region remains future research, not completed work.

Evidence: [study and reproduction](docs/iterations/2026-12-01/recovery-region/README.md),
[final analysis](docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/README.md),
[combined figure PDF](docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/recovery_maps.pdf),
[independent final audit](docs/iterations/2026-12-01/recovery-region/final_composite_verification_stage05/composite_report.json),
[compact frozen evidence archive](docs/iterations/2026-12-01/recovery-region/evidence/preserved_campaigns.zip),
[archive verification](docs/iterations/2026-12-01/recovery-region/evidence/preserved_campaigns.verification.json).
Archive:4,047CRC/hash-verified members,7,467,192bytes,
SHA256 e0b3c0151120ebbced6786161d302c135e487473b0e356e6750062b8d26498ed.
Its manifest indexes466localrawrecordings (465primary+1diagnostic),
335,054,789bytes; large arrays/workspaces remain local at the bound paths.
All original setup failures, metadata correction, interim snapshots and exact
source revisions remain preserved. Later final figures do not replace them.
Final figure stage06 adds explicit fixed initial-condition captions to preserved
stage05. The numerical reports are byte-identical; no physics was rerun.

### I-118 — 2026-12-01 / Lyapunov, cost and recovery diagrams proposed

Question: The user asks whether the controller has a Lyapunov function and
whether a region-of-attraction or cost diagram can be shown. Make the actual
local LQR value function explicit and pair it with the measured I-117 recovery
map, without presenting either as a common nonlinear-controller certificate.
Change: Reuse the saved I-116 A/B/K/T/P matrices and I-117 final-stage06 outcomes.
No controller changes, finite-difference reruns or new physical simulations.
Use a true physical roll/roll-rate section only if those directions lie in the
saved reachable subspace. Preserve exact analysis/plot sources before execution.
Baseline: I-114 gain cache, I-116 local MuJoCo design-model analysis and I-117
native Gazebo/DART finite-time recovery experiment, all at the recorded versions.
Conditions: Original design bounds 1.5/0.6/0.6 N m and 0.3/0.3 m/s for the
local LQR; I-117 uses 0.6 m/s live belt caps and its unchanged declared gates.
Evidence under docs/iterations/2026-12-01/lyapunov-roa/ will distinguish the
local reduced-linear calculation from the already completed nonlinear trials.
Observed preflight: The shell-A pure roll/rate plane is not contained in its
reachable subspace; its old projected ellipse cannot be relabeled as an
all-other-states-zero section. The belt-A point at pi/2 (index34) does contain
both physical directions to numerical precision. Use that verified section.
Decision: Plot actual quadratic contours/input-admissible sublevel and full
reduced-linear V decay, then a separate sampled roll/pitch recovery diagram.
Do not overlay ellipses on different axes or label orange 10s non-settling
points as proven outside the asymptotic ROA. Full validation is pending here.

### I-118 completed — 2026-12-01 / local Lyapunov and empirical diagrams retained

Question and decision: Make the real LQR cost and Lyapunov function visible,
with a useful recovery diagram. Retain two separately labeled figures: local
linear Lyapunov analysis and measured nonlinear finite-time body/task recovery.
No controller, estimator, parameters, acceptance gates or physical records change.
Baseline and conditions remain I-116's saved fixed MuJoCo design models and
I-117's native Gazebo/DART plane study. This iteration adds zero physical
simulation episodes and zero finite-difference linearizations.

Implemented mathematical result: For each fixed reduced design, normalized
input v=-Kc z minimizes J=sum(z'Qc z+v'R v), and V=z'Pz is its optimal remaining
cost. The Riccati identity gives V_next-V=-z'(Qc+Kc'R Kc)z<0 for nonzero z.
The representative belt-A index34 at shaft pi/2 has 13 reachable coordinates,
minimum P eigenvalue0.0622131, positive decrement-matrix minimum0.00132526,
and relative identity residual1.18e-13. Its true roll/rate section, in degrees
and degrees/s, is V=6.72903 theta²+1.14374 theta omega+0.224090 omega².
The actuator-admissible full-sublevel value is rho=0.354303169841, limited by
the shaft row under original1.5/0.6/0.6Nm and0.3/0.3m/s design limits.
The section crosses zero-rate at±0.229462deg and zero-angle at±1.257407deg/s.
These are conservative section intercepts, not maximum recovery bounds.

Validation: Four deterministic full13D matrix recurrences from declared
section points decrease V at every step. Maximum step-identity error1.10e-15,
maximum accumulated-cost-plus-terminal-value discrepancy1.15e-13. Independent
reconstruction checks the physical initial plane (maxerror6.15e-15), contour
level (2.78e-16), matrices, allrecurrences, source and artifact hashes. These
are algebraic checks on saved models, not four new physical trials or a full
repository test suite. Full reduced trajectories need not remain in the
2D initial plane. The full18state lift is semidefinite; no nonlinear switched
controller certificate or common Lyapunov function is claimed.

Rejected interpretation and corrections: Shell-A pure roll/rate directions
have reachable-subspace residuals0.09575/0.03065; its historical projected
ellipse cannot be relabeled an all-other-errors-zero section. Belt-A residuals
4.03e-14/1.13e-14 permit the plotted section. Two independent-review attempts
failed a needlessly tight1e-14 saved-versus-recomputed scalar comparison; the
actual roundoff difference was1.2379e-14. The initial mistaken diagnosis blaming
a zero-row division warning is preserved with an explicit correction. A zero
actuator-gain row now contributes an infinite bound, and the comparison uses
1e-12. No physical criteria or outcomes changed. Local plot stage01 had
caption overlap and the harmless zero-row warning; stage02 fixes layout and
guards that division, with H/rho/recurrences unchanged. Empirical render
stage01 had a legend/axis collision; stage02 fixes layout only. Earlier sources
and outputs remain intact.

Empirical diagram: Replot all324 I-117tilt positions, no outcome-based exclusion:
299 recovered,22upright but notsettled by10s,3originalstartup gaps. Valid counts
are shellA58/80, shellB80/80, beltA80/80, beltB81/81. These remain a subset of
the prior468selectedstart study, not a new campaign. No interpolated boundary
or inference that orange points are outside an asymptotic ROA is drawn.
The cost equation belongs in Methods; the two separate figures belong in
Results. Dated presentation notes now record that distinction.

Evidence and reproduction: [explanation and diagrams](docs/iterations/2026-12-01/lyapunov-roa/README.md),
[local numeric report](docs/iterations/2026-12-01/lyapunov-roa/local_lyapunov_stage02/report.json),
[mathematical review and preserved failures](docs/iterations/2026-12-01/lyapunov-roa/review/README.md),
[independent final figure audit](docs/iterations/2026-12-01/lyapunov-roa/review/figure_audit.json),
[empirical point report](docs/iterations/2026-12-01/lyapunov-roa/empirical_diagram/stage02/report.json).
Exact executed sources, input hashes, contour/recurrence arrays, all plotted
points and both figure revisions are compact tracked-location evidence.

### I-119 — 2026-12-01 / poster synthesis and supplemental metrics proposed

Question: After discussing the dimensional limitations of the Lyapunov
ellipse, the user asks how best to present the work and which other results
matter. Prioritize the strongest complete-controller evidence, keep local
mathematical claims scoped, and inspect existing records for useful metrics.
Change: New presentation only, plus descriptive reductions of saved I-117
records. No controller/estimator/plant changes, new physics or retuning.
Baseline: I-116 final contact/preview report, I-117 final-stage06 recovery
report and bound histories, I-118 verified local Lyapunov calculation.
Proposed presentation: Three result questions—recovery, contact estimation,
preview tradeoff. Use the shell-A recovery map, four-support outcome counts
and the previously registered posthoc trajectory pair. Move cost and local
Lyapunov identities into a compact Methods/theory box; preserve the ellipse
as supporting material rather than implying it is the robot's full ROA.
Additional analysis: Describe sustained-through-end settling time conditioned
on successful trials, and applied actuator-limit usage without causal claims.
Always retain the unsettled/setup-failure counts and the18overlap distinction.
Decision: Assemble a concrete results-column draft and verify its arithmetic,
source bindings and visual legibility. A matched preview-on/off experiment
may be recommended as missing evidence; it is not launched in this iteration.
Evidence destination: docs/iterations/2026-12-01/poster-results-synthesis/.

### I-119 completed — 2026-12-01 / results-column synthesis retained

Question and outcome: Give the poster a clear control story without promoting
a two-coordinate local ellipse into the full robot's ROA. The retained Results
column leads with measured recovery, then estimator behavior near handoffs,
then preview recall and false alarms. A separate compact Methods box shows
J, V and the local Riccati decrease identity. Existing controller, estimator,
physics, parameters and acceptance criteria are unchanged; zero new physical
episodes and zero new finite-difference models are added.

New descriptive result: Among the 299 successful I-117 tilt histories,
sustained-through-end settling time has median 2.15 s, 95th percentile 3.23 s
and maximum 7.36 s. These are conditional on success; the 22 upright-unsettled
and three invalid tilt starts remain displayed. Four nominal holds have zero
settling time; excluding them gives median 2.16 s and the same 95th percentile.
Across all 443 successful unique histories the median is 2.16 s and the 95th
percentile 3.19 s; these are kept separate from the tilt-view caption. Timing
uses the earliest saved sample after which all four fixed inequalities remain
true through the 10 s recording, at 5 ms resolution, not a claim about infinity.

Supporting limit-usage result: 102 of 465 valid primary histories reach an
applied actuator limit: 100 successful and two unsettled. Thus 20 of the 22
unsettled histories never reach a modeled applied-command bound. This does not
identify the failure mechanism or establish a causal saturation effect. The
longest single-actuator summed at-limit duration in one history is 95 ms;
actuator intervals can overlap and are not necessarily continuous. The
separate diagnostic and 18 reused rate/tilt overlaps are not extra histories.

Source and verification: Supplemental reduction binds the original final
report and 465 logger summaries; all timing/limit comparisons match exactly.
Independent sorted-order quantiles and payload hashes pass. The new poster
binds the I-116/I-117 reports and the same two previously registered posthoc
example trajectories. Displayed recovery counts, support denominators, timing,
contact errors and all three preview baselines independently match sources.
Nine poster artifact hashes, seven input hashes, exact renderer parity,
local links and structural/text parsing of both one-page vector PDFs pass.
These are analysis/delivery checks, not a full repository suite.

Presentation revisions and setup corrections: Stage01 used the earlier
98.81% both-loaded overall label agreement. Stage02 uses 98.57% all-row
agreement against 92.84% transition-window agreement, so both bars include
no-support labels, and improves preview spacing. The original 98.81% remains
valid and preserved; no underlying classification changes. Stage03 explicitly
states other initial physical states are nominal and names held geometry as
the preview comparison baseline. All earlier render/source stages remain.
An initial supplemental read-only query assumed an invalid row had a metric
field and raised KeyError; a guarded lookup corrected it before the reduction.
A PDF-check dependency was absent and was installed only under /tmp. The first
root delivery check then rejected the valid 450-character Methods asset using
an arbitrary greater-than-500-character rule; the corrected check verifies
one page and the required content instead. Failed check/diagnostic receipts
remain; no figures or scientific thresholds were changed for this correction.

Learning and decision: The largest Results panel should explain initial
support/direction dependence and why staying upright differs from returning
to the target. Recovery speed is a useful extra caption. Estimator handoffs
and preview false alarms are more informative than headline averages alone.
The three preview baselines remain visible; no closed-loop tracking benefit
is inferred from forecast accuracy. A matched preview-on/off intervention and
later noise/model-uncertainty study are proposed only, not run. Retain the
ellipse as supporting local theory. Dated presentation notes and project
reading links now point to the revised presentation.

Evidence: [recommendation and final assets](docs/iterations/2026-12-01/poster-results-synthesis/README.md),
[Results PDF](docs/iterations/2026-12-01/poster-results-synthesis/poster/stage03/poster_results_column.pdf),
[Methods box](docs/iterations/2026-12-01/poster-results-synthesis/poster/stage03/methods_theory_box.pdf),
[supplemental metrics and reproduction](docs/iterations/2026-12-01/poster-results-synthesis/supplemental_metrics/README.md),
[delivery verification](docs/iterations/2026-12-01/poster-results-synthesis/delivery_verification.json),
[delivery setup corrections](docs/iterations/2026-12-01/poster-results-synthesis/delivery_setup_correction.json).
Full raw trajectories remain local at their original bound paths; compact
reports, exact executed sources, CSVs and editable SVG/PDF assets are preserved.

## Evidence preservation and reproduction

Compact report/plot/test snapshots live outside ignored `results/`. The dated
manifest records their original locations and hashes, the original per-campaign
provenance, and a media inventory. Full MP4s and NPZ rollouts remain local. A
shareable presentation bundle includes these notes and three selected clips.
The first presentation bundle captured I-01–I-10; the I-11 follow-up above is
preserved separately with its own evidence manifest.
The completed I-12–I-14 configuration study has a separate
[presentation/evidence index](docs/iterations/2026-11-25/configuration-study/README.md)
and [manifest](docs/iterations/2026-11-25/configuration-study/manifest.json).

Original experiment sources included uncommitted edits. Source hashes identify
the recorded versions, but cannot recreate missing historical source files.
The snapshot's `source/` folder preserves the relevant current controller,
diagnostic, script, and test files at the end of this backfill. It is explicitly
a later source snapshot, not the exact tested source of every historical run.
Archived local reproduction scripts are retained as evidence; some derive paths
from their location and must be restored to their original manifest paths to run.
Current-source reruns are new experiments, not guaranteed bitwise reproductions.

The current focused runner and comparison tool are
[run-contact-diagnostics.py](scripts/run-contact-diagnostics.py) and
[compare-contact-allocation.py](scripts/compare-contact-allocation.py).
Run them inside the Gazebo environment described in [GAZEBO.md](GAZEBO.md):

```bash
MUJOCO_GL=egl python scripts/run-contact-diagnostics.py --variant baseline --output results/new_iteration/baseline
MUJOCO_GL=egl python scripts/run-contact-diagnostics.py --variant bounded --output results/new_iteration/bounded
MUJOCO_GL=egl python scripts/run-contact-diagnostics.py --variant bounded --effort-weight .005 --output results/new_iteration/stronger
MUJOCO_GL=egl python scripts/run-contact-diagnostics.py --variant bounded --adaptive-effort --output results/new_iteration/adaptive
python scripts/compare-contact-allocation.py --baseline results/new_iteration/baseline --candidate results/new_iteration/adaptive --output results/new_iteration/comparison
```

## Template for future iterations

```text
ID / date / status: proposed | implemented | run | analyzed | retained | rejected
Question or hypothesis:
Change and parameter values:
Baseline campaign / source revision or hashes:
Simulator, model, measurements, routes, initial conditions:
Experiment and acceptance criteria:
Observed outcome, including regressions/setup failures:
What this establishes and what remains uncertain:
Decision and next hypothesis:
Evidence: raw report, compact snapshot, plot, video, test log, reproduction command
```

Append results to a new entry or clearly dated follow-up. Keep earlier results
and rejected candidates visible when the preferred approach changes.
