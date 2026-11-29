# I-108 — continuous matching and loaded-belt takeover

**Completed: speed steps are much smaller; departure changes only slightly.
The candidate fails its paired continuation criteria and still fails rotation
settling. Keep native defaults unchanged.**

[Full45s comparison at2×](../../../../results/belt_handoff_continuity_20261129/publication/full_stage01/straight_native_vs_S_full_2x.mp4)
and [20–24s event at1×](../../../../results/belt_handoff_continuity_20261129/publication/event_stage01/straight_native_vs_S_event_1x.mp4)
show recorded Gazebo motion rendered from saved poses, with raw native demand,
matching speed, takeover weight and actual emitted speed displayed separately.

| Recorded measure | Native N | Handoff S |
| --- | ---: | ---: |
| Largest belt-B step,20–45s held inputs |0.578787m/s|0.015000m/s|
|20–24s path-departure peak |151.014mm|146.930mm|
|20–24s50ms acceleration peak |4.212m/s²|3.622m/s²|
| Whole45s50ms acceleration peak |4.613m/s²|4.541m/s²|
| Final2s maximum goal distance |10.619mm|18.005mm|
| Final2s maximum XY speed |46.562mm/s|2.350mm/s|
| Final2s maximum total angular speed |0.29609rad/s|0.11437rad/s|
| Final2s maximum absolute world-Z spin |0.04764rad/s|0.11366rad/s|

The final goal-distance increase is the sole failed paired continuation check.
It remains inside the20mm absolute goal-distance threshold, but violates the
prospectively fixed non-worsening comparison. S passes11of12 original performance
checks, versus N9of12. **Both still fail full-platform rotation settling**
(limit0.05rad/s). Lower total angular-speed maximum does not establish better
yaw settling: world-Z spin is worse. Whole tilt and angular-speed peaks are
unchanged. Original native-output policy is unchanged for N and changed for S;
declared-policy validity and native feedback-input routing are checked separately.

Both fresh cases complete45s/9001rows, observed exit0 and no physical failure.
N matches all79 original I91 fields; S matches all79 for4000pre20s rows and
physical/observer/prior input through the20s pre-actuation row. First changed
input is20.000s, first changed recorded q/v20.610s. Each event capture contains
4000actual1ms solves/800holds, zero failed holds. Independent510report-field
comparisons agree, maximum difference4.44e−16. These are two physical episodes,
not21simulations;10feature/7runner/4independent arithmetic contracts are scoped
checks with earlier repeated counts explicitly overlapping.

At the initial20.605s takeover, raw native B would be.255615m/s. S uses a
matching target.008172m/s and alpha.04167; it emits.017091m/s from preceding
.002091m/s. The output transition works as designed. The later path departure
remains almost as large, so this does not establish a successful motion-recovery
fix. It also does not exonerate belt action: S still uses loaded feedback and
alters contact/other-command histories after state divergence. This combined
policy cannot separate matching, load blend, slew, belt, shell and terrain causes.
The upstream native joint-reference burst is retained.

Decision: preserve the implemented opt-in experiment and its smoother output,
reject this setting as a baseline replacement under the frozen criteria, and
retain the native defaults. No tuning sweep, extra arm or gap-speed trial ran.
The total-belt counterfactual and higher gap-entry momentum remain separate
untested questions.

## Original preregistered design, retained

The user authorizes testing the handoff discussed after I107. The hypothesis is
that an incoming drive should retain compatible tangential speed while its
balance feedback takes over continuously, rather than replacing a small
preparation command with a large LQR command in one update.

I107 already established early preparation and abrupt loaded feedback. It did
not establish the complete cause of the departure or prove smoothing improves
tracking. This trial changes matching, load blending and final slew together;
it cannot assign any observed benefit to one of those changes separately.

## Fixed comparison and policy

Two fresh45s Gazebo Harmonic8.10/DART6.19.5 recordings: native N and candidate
S, original I91 straight trajectory, shaft−1rad, yaw113deg, original terrain,
5ms control/1ms physics, exact simulated body/joint state and inferred online
contact. Keep original LQR gain bank, observer, contact estimator, rolling
feedforward,120ms geometric preview and1.5/.6/.6N m torque caps. Belt operating
caps remain.6/.6m/s; original gain design uses.3/.3m/s. No solver contact truth,
map or additional sensor enters control.

S changes only the final belt-B command, index4. Before rounded control index
4000(20s), return native commands exactly. After20s continue through the end;
do not restore raw commands abruptly at24s. This clock enable isolates the
known event and is a diagnostic study condition, not a deployable trigger.

At each enabled update, use the existing preview's belt-B target `m` when its
blend is positive or inferred belt-B load fraction is at least.05; otherwise
use `m=0`. Do not add a preview or model integration. Let `alpha_target` be
`clip(inferred_fraction/.05,0,1)`. Start alpha at zero and move toward its target
by at most `dt/.120` per update, retaining state through support chatter.
Set desired belt speed to `(1-alpha)*m + alpha*native_applied_B`. Then limit
the total output to the intersection of the original amplitude box and the
**actually preceding applied speed**±`3*.005=.015m/s`.

Missing/degenerate matching geometry uses native applied speed as desired,
retaining the final slew bound and a separate diagnostic. Invalid nonfinite
data, duplicate targets or invalid clocks fail explicitly. Alpha still updates
from inferred load. The3m/s² slew and120ms blend are numerical study assumptions,
not identified motor dynamics or a stability guarantee. Matching uses measured
motion and geometry, not a copied shell angular rate or desired speed.
The scalar speed bound does not bound body acceleration, contact force or the
change of the world-frame drive direction as geometry changes.

Keep native requested/applied/clipping and all raw command components in the
sidecar. Return the used bounded belt B to the actual plant, mirror and next
observer interval. Change only that belt slot in recorded requested output;
its clipping delta is zero. Preserve other requested/clipping slots, references,
gain/error, observer and preview state. Add a separate post-native delta so the
command ledger remains reconstructable. Other control channels naturally
change after physical histories diverge; their control laws remain native.

## Frozen evaluation and media requirements

Require fresh N to match all79 original I91 fields. Require N/S all79 equality
before20s, physical/observer/prior input equality through the20s pre-actuation
row, actual1ms held-input consistency and declared command-ledger closure.
Retain every original I91 performance threshold and both used/raw native target
views. Existing native failures remain failures. Score fixed20–24s event,
full0–45s and final43–45s windows; retain the unheld terminal command label.

Before seeing S outcomes, the continuation requirements are: lower event path
peak; held belt steps<=.015m/s; no newly failed original performance checks;
whole-run50ms acceleration, absolute tilt and full angular-speed peaks each
no greater than N; final goal-error, XY-speed and angular-speed maxima each no
greater than N. Use1e−9 numerical tolerance only for paired non-worsening
comparisons. Completion, experiment validity, continuation and original full
acceptance remain separate. Even a single-case pass does not change defaults.

Record all1ms contact diagnostics20–24s, including zero-normal tangential rows.
Fixed media: full0–45s comparison at2× and20–24s event at1×. Show recorded
motion and matching/load/takeover/total-speed information. Preserve source,
settings, focused contracts, evaluation/media registrations and actual-environment
preflight before either physical launch. No parameter sweep or extra candidate
is authorized merely by completing this comparison.

The earlier total-belt blackout proposal is not this policy and is not run here.
Faster approach momentum at the gap also remains a separate, untested question.
This experiment does not claim to fix the gap or establish a general handoff.

## Reading and reproduction evidence

[Four-page findings PDF](evidence/analysis/findings_stage01/I108-belt-handoff-findings.pdf),
[world-Z spin and reading-QA qualification](evidence/analysis/reading_qualification.md),
[event plot](evidence/evaluation/completed_stage01/event.png),
[primary report](evidence/evaluation/completed_stage01/report.json),
[independent comparison](evidence/verification/comparison_stage01/report.json)
and [media QA](evidence/publication/qa_stage01/report.json) are tracked.
The PDF is unchanged; its source figures were visually checked, while a PDF
raster tool was unavailable. Source-figure QA is not claimed as PDF raster QA.

The [adapter](evidence/feature/adapter.py), [stateful handoff law](evidence/feature/handoff.py)
and [settings](evidence/feature/settings.json) are exact reading copies of the
frozen opt-in feature. Their imports require the original layout. The
[exact source archive](exact_sources.tar.gz), [source hashes](source_manifest.json),
[compact manifest](manifest.json) and [curation receipt](curation_receipt.json)
distinguish executed source from later display/curation code. The full local
archive is `results/I108-belt-handoff-continuity-full-evidence-20261129.tar.gz`;
it is separate from the compact reading copy. [Reproduction commands](../REPRODUCE.md)
explain the bound source/data/environment requirements and fresh destinations.

Local work/evidence root: `results/belt_handoff_continuity_20261129/`.
Earlier I107 closed reports, source and bundles remain unchanged.

The selected reading bundle is
`results/I108-belt-handoff-continuity-review-20261129.zip`, with its separate
[member/hash receipt](review_bundle_receipt.json). It includes both videos,
current context and this compact study; dense raw campaigns remain separate.
