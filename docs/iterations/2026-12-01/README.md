# Research presentation notes — 2026-12-01

**I-116: the poster gains quantitative control and estimation results.**
Use the [replacement results column](poster-control-analysis/poster/revision03/poster_results_panel.pdf)
and [analysis/evidence index](poster-control-analysis/README.md). Keep the Mars
movie as context, while the results column explains local stability, contact
assignment accuracy and geometric anticipation. This is new analysis of the
existing system, with no new controller or Gazebo episode.

The unchanged I-114 gain library has 80 retained operating points whose
reachable linear dynamics are stable: spectral radius 0.99607–0.99644 per 5 ms,
with the discrete Lyapunov identity verified. Full-state neutral modes remain.
The flat MuJoCo design calculation does not certify the scheduled Gazebo
controller's nonlinear region of attraction or handoff stability.

Across the full saved Mars episode, equivalent-point RMSE is 2.11 mm and
loaded dominant-family agreement is 98.81%. Within ±120 ms of physical label
changes, agreement is 92.84%; the complete table retains the 507 low-load rows
that the observer labels loaded. Ideal simulator state was supplied to the
observer. These are not noisy hardware measurements.

For currently unloaded families, future geometric exposure detects 122/282
sampled load activations versus 27/282 for current-geometry persistence, with
68 versus 22 false positives. Inferred-load persistence detects 151/282 but
has 233 false positives. Present this tradeoff rather than claim universally
better prediction. Native preview uses each family's selected horizon up to
120 ms and predicts geometry, not future force or contact probability.

The lecture notes support Lyapunov analysis, hybrid-switching qualifications
and observer dynamics. Their exact page references appear in the
[mapping](poster-control-analysis/lecture_mapping.md). An
[empirical recovery-map protocol](poster-control-analysis/recovery_study_protocol.md)
led to the separately recorded I-117 experiment below. A preview on/off
intervention remains proposed, not completed. A linear ellipsoid and a recorded
route cannot substitute for those experiments. Earlier I-114's 7/12 checks and all failed trials remain unchanged.


**I-117: measured recovery depends on the starting support and lean direction.**
The [recovery study](recovery-region/README.md) and
[plain explanations](recovery-region/analysis/PLAIN_LANGUAGE.md) address what
local stability, contact estimation and preview actually establish. I-117 adds
new Gazebo/DART trials with native N unchanged: flat infinite plane,
9.81 m/s² gravity, ideal simulated motion measurements, stationary XY target,
original gain cache and 0.6 m/s live belt limits. This is not a Mars-gravity or
rough-terrain recovery test.

The completed 324-position tilt sweep covers roll and pitch from −8° to +8°
in 2° steps at four initial support poses. Of 321 valid 10 s episodes, 299
settle and 22 remain upright but unsettled. Shell A accounts for all 22; shell
B and both belts settle in all their valid sampled tilt starts. Three native
startup failures remain invalid cells, not controller falls. One separately
identified diagnostic repeat is not substituted into the primary map.

A 10 s trial counts as recovered only when it stays within all four limits
throughout its final 2 s: tilt <0.5°, XY goal error <20 mm, XY speed <20 mm/s and
full body angular speed <0.05 rad/s. Heading and internal material angles are
not required to return to their initial values. Hence present these as
**sampled finite-time recovery maps**, not a proved nonlinear region of
attraction or a claim about every internal state.

The completed shell-A/belt-A roll/rate sweep adds 144 unique starts; all settle.
With 18 exactly reused zero-rate cells, all 162 grid positions recover within
roll ±8° and roll-rate ±40°/s at zero pitch. This does not find their outer
recovery boundary. The combined selected study is 468 unique starts: 465 valid
episodes, 443 settled, 22 upright-unsettled and three invalid startups. No
controlled episode falls. The separate diagnostic is not included in this count.

Eight original speed-case attempts stopped before control on an overly broad
mixed-unit startup check. A separately frozen validation-only correction
preserves all failed attempts and exact before/after sources. Requested and
actual starts for all eight repeated cases are bit-identical; controller,
physical reset and recovery criteria did not change. Independent reduction of
all 465 completed primary records passes.

Use the [final recovery figures](recovery-region/analysis/final_stage06/recovery_maps.pdf)
and [result table](recovery-region/analysis/final_stage06/README.md). For the
poster, the useful conclusion is: **the tested recovery depends on the initial
support and lean direction; surviving upright does not always mean returning
to the target.** The rate slice is successful across its sampled domain, so do
not draw a claimed boundary at the edge of that grid. Full-state asymptotic
convergence remains unproved; some internal wheel rotation persists after the
specified body/task criteria pass.


**I-118: show the actual Lyapunov function alongside measured recovery.**
The [Lyapunov/cost explanation and diagrams](lyapunov-roa/README.md) use the
saved I-116 design matrices and I-117 trials; no physical simulation is added.
Each fixed reduced LQR design has `V(z)=zᵀPz`, equal to its optimal remaining
quadratic cost. The Riccati identity shows that `V` decreases. This family of
local functions is not a common Lyapunov function for the complete nonlinear
controller with inferred contact, gain blending, preview and clipping.

The belt-A design at shaft π/2 supports a genuine roll/roll-rate section with
other initial physical errors zero. Its conservative input-admissible level
is `V<=0.35430317`; the shown four full reduced-linear recurrences decrease
monotonically. The complete 13-dimensional sublevel is invariant for this
fixed linear model; the displayed two-dimensional plane need not be. Its
small intercepts are not maximum recoverable disturbances. The earlier
shell-A ellipse remains a projection and cannot be relabeled as this section.

For the poster, put the quadratic cost in Methods. Use
[local Lyapunov analysis](lyapunov-roa/local_lyapunov_stage02/lyapunov_function.pdf)
and [measured recovery](lyapunov-roa/empirical_diagram/stage02/empirical_recovery_region.pdf)
as distinct results. The latter retains all 324 tilt starts: 299 recovered,
22 upright but not settled by 10 s, three setup gaps. The figures use different
coordinates and models; do not overlay them or claim a certified nonlinear
ROA. Independent algebraic/figure audits pass; all setup and presentation
corrections remain preserved.


**I-119: present recovery, contact estimation and preview as three questions.**
The [recommended results column](poster-results-synthesis/poster/stage03/poster_results_column.pdf)
places measured recovery first, using shell A's mixed outcome map, four-support
counts and the previously selected equal-lean trajectory pair. The
[small Methods/theory box](poster-results-synthesis/poster/stage03/methods_theory_box.pdf)
retains the LQR cost and local Lyapunov identity. Keep the ellipse as supporting
material rather than the headline for the full controller. This refines the
presentation hierarchy after the dimensional limitations were discussed.

A new reduction of saved records adds a recovery-speed result: among 299
successful tilt histories, median sustained settling time is 2.15 s, the 95th
percentile is 3.23 s, and the maximum is 7.36 s. The 22 unsettled and three
invalid starts remain visible; the timing statistic is conditioned on success.
The definition requires all four original bounds to remain satisfied through
the end of the 10 s recording. The
[supplemental report](poster-results-synthesis/supplemental_metrics/README.md)
also shows that 20 of the 22 unsettled histories never reach an applied actuator
limit. This is descriptive evidence, not proof of the failure mechanism.

The estimator comparison now uses a consistent all-row label definition:
98.57% overall versus 92.84% near transitions, both including no-support labels.
The earlier 98.81% both-loaded figure remains valid and is retained in supporting
reports. Point RMS 2.11 mm / 95th percentile 4.02 mm still use both-loaded samples.
Preview retains all three baselines and false-alarm counts, with no claim of
improved closed-loop performance. A matched preview-on/off test is the
highest-priority missing experiment; it remains proposed, not run. No
controller or physical data changes.
