# I-111 — coordinated balance/rolling references with ideal terrain preview

**Status: completed and analyzed; C/P candidates rejected, native retained.**
The user asked us to choose the best project step after the I110 diagnosis.
We tested the control interface for advance terrain information before
revisiting cameras. The fixed design below is retained alongside its result.

[Four-page findings PDF](evidence/analysis/findings_stage01/I111-coordinated-preview-findings.pdf)
and [whole-recording plot](evidence/analysis/findings_stage01/page_2.png).
Local videos, all three panels at the same physical time:

- [Full comparison, 2x](../../../../results/coordinated_terrain_preview_20261129/publication/full_stage01/bank_N_C_P_full_2x.mp4)
- [Bank-entry comparison, 5–13 s at 1x](../../../../results/coordinated_terrain_preview_20261129/publication/focus_stage01/bank_N_C_P_focus_1x.mp4)

## Fixed three-arm comparison

All three runs use the immutable I109 transverse bank, the same1.2m straight
+x reference at.06m/s, shaft−1rad/yaw0/free heading,5ms control/1ms physics,
32.5s recording and10s goal hold after22.5s. Native LQR/gain bank, momentum
observer, current support/gain/holding compensation and.6m/s operating belt
caps remain. N must reproduce all50 closed I109 native precision arrays.

- **N:** original native baseline.
- **C:** native observer-derived desired tilt through the existing two-stage
  TiltReference shaper (time constant.08s, maximum15deg/s, active from0), with
  its whole angular-rate reference also included in rolling contact kinematics.
- **P:** the same C method plus ideal-map future-minus-current tilt contrast
  evaluated on the nominal path at t+.5 and t, capped at2deg before shaping.

The native28deg tilt disk remains. Preserving the current equivalent-support
contribution matters on rims; mapped ground normal does not simply replace it.
Future terrain does not replace the holding torque appropriate to current
support. Minimal desired-up angular motion excludes carried actual-yaw rate;
heading remains free. Body angular velocity is expressed in the actual body
frame for feedback and contact Jacobians. Current inferred contact points,
not future solved contacts, supply rolling geometry.

C combines shaping and coordination, including approximately.16s cascade lag.
It is not a coordination-only ablation. P−C tests additional preview on that
shared method. P is an ideal-information experiment, not a depth-camera capture,
visibility, calibration or SLAM test. It uses no future actual robot state/load.

A conditional native-preference bounded least-squares fallback is used only
when unconstrained drive references exceed20rad/s or.6m/s. Bounds/residuals are
reported. This tests kinematically coordinated references, not a certified
feasible dynamic trajectory, constrained LQR or a motor torque-speed envelope.

## Decision criteria and evidence boundary

P is primary; C is diagnostic. P must reduce both moving and whole-recording
absolute lateral peaks by20% versus N and10% versus C. All12 I109 absolute
thresholds remain unchanged, including final30.5–32.5s full-platform rotation.
Used-reference and raw-current-native-reference attitude views are separate;
a moved target cannot silently make a success claim.

Additional predeclared engineering margins versus N: whole50ms acceleration,
absolute tilt and full angular peaks<=1.10N; moving geometric/timed RMS<=1.05N;
final goal maximum<=N+2mm, XYspeed<=N+2mm/s and fullangular<=N+.005rad/s,
while also meeting the original absolute limits. These are study choices,
not measured hardware specifications or changed historical gates.

Pre-entry0→5.9166667s (nominal reference reaches x=.25m) is reported explicitly;
that marker is not actual physical contact onset. Whole-recording errors count
preparation motion so a reduction cannot be claimed by hiding an earlier peak.
Completion, integrity and acceptance are distinct. Preserve stalled, fallen,
incomplete, setup-failed and rejected cases; no automatic retry or outcome tuning.

Native-only identity flags remain true for N and truthfully false for changed
C/P references/output. P's old blanket no-terrain-access flag is false, with a
separate declared ideal-information guard. Contact truth remains evaluation-only.
Actual used inputs reach the plant/mirror/next observer interval. Preserve raw
native and used references/commands, target rates, rolling residuals, bounds
and filter/cache state in the ledger.

## Fixed deliverables

Three fresh serial recordings only after source/contract/freeze/environment
preflight and root GO. Full0–32.5s comparison at2x and fixed5–13s comparison at
1x, all three panels at the same physical time with actual terrain mesh.
Reports, independent checks, findings PDF, source snapshots and failed stages
are preserved. No baseline promotion follows one test.

Local evidence: `results/coordinated_terrain_preview_20261129/`.
The [I110 diagnosis](../bank-entry-diagnosis/README.md), I85 extra-lean and
I87/I88 rate-only regressions remain unchanged. Results will be appended to
this fixed design rather than replacing it.

## Completed result — 29 November 2026

Exactly three fresh serial Gazebo Harmonic/DART episodes completed 32.5 s
with exit 0, 32,500 actual 1 ms solves and 6,500 held commands each. No physical
failure, retry, extra arm or outcome tuning occurred. N reproduced every one
of I109's 50 precision arrays byte for byte. All 49 compared C/P precision
arrays were identical for the 1,084 rows before preview contrast first became
nonzero at 5.420 s. The intentionally different no-map flag is excluded and
sidecar metadata differs. Six physical/observer/prior-input fields also match
at activation.

| Quantity | N: original | C: coordinated, no map | P: C + ideal preview |
|---|---:|---:|---:|
| Whole/moving lateral peak (mm) | 28.913 | 43.204 | 68.303 |
| Moving geometric RMS (mm) | 11.242 | 17.496 | 28.262 |
| Moving timed RMS (mm) | 13.779 | 23.180 | 29.454 |
| Whole 50 ms acceleration peak (m/s²) | 1.902 | 1.744 | 1.124 |
| Whole absolute tilt peak (deg) | 7.145 | 8.207 | 5.980 |
| Whole full angular-speed peak (rad/s) | 0.44610 | 0.42766 | 0.31388 |
| Final 2 s maximum goal distance (mm) | 0.311 | 1.584 | 0.988 |
| Final 2 s maximum XY speed (mm/s) | 1.403 | 0.663 | 1.133 |
| Final 2 s maximum full angular speed (rad/s) | 0.006817 | 0.021073 | 0.011377 |
| Original absolute application checks | 12/12 | 12/12 | 12/12 |

All three pass the original absolute checks in both USED-target and
same-state raw-current-native-target views, including final rotation settling.
Those are two views of the same runs, not independent physical trials.
Nevertheless P fails the benefit criterion: lateral peak is 136.2% higher
than N and 58.1% higher than C. Both candidates fail the relative RMS tracking
guards. C additionally fails relative tilt and final angular-speed guards;
it does **not** fail the original absolute settling limit. P's smoother peaks
do not compensate for worse tracking.

Whole lateral RMS is 9.023/14.146/22.947 mm; integrated absolute cross error
is 0.1590/0.2585/0.3865 m·s for N/C/P. Pre-entry nominal-window lateral peaks
are 1.124/1.558/1.558 mm, with no 2/5/10 mm exposure. This was not an apparent
improvement achieved by hiding preparation error. The frozen held-start
exposure mask can include its final hold through 5.920 s, up to 3.333 ms
beyond the nominal 5.916667 s boundary; it is not an impact-latency measure.

Independent frame, desired-up derivative, contact Jacobian, rolling RHS,
least-squares, map station/normal/contrast and reference-policy checks pass.
The primary and independent reports agree on 3,327 selected metric values
(maximum discrepancy 2.84e-14). A later, explicitly post-summary supplement
checks all C/P shaper-input projections and ideal query clocks; it passes and
changes no performance criterion. Actual used-input propagation is verified.

No clipping, solver failure, bounded fallback or active allocation bound
occurred. C/P have 226/95 rows with rolling least-squares residual above 1e-8,
including the terminal row in the 6,501-row coverage. Residual means reference
compatibility error, not measured slip or a motor's causal force contribution.
Native's zero field is a sentinel because it does not use this new allocator;
it is not a comparable measured residual. Coordination does not certify that
the dynamics can follow the requested motion.

## Decision, limitations and preservation

Keep the original LQR, momentum observer, inferred-contact feedforward and
existing 120 ms local geometric drive preparation. Do not adopt C/P or add
camera complexity on the strength of this result. The experiment rejects one
fixed reference method on one bank, initial phase, yaw and speed. It does not
show that terrain mapping is generally useless, identify a unique physical
cause, or establish that the native 29 mm excursion is necessary or optimal.
P also uses the nominal future path, not a dynamically optimized future state.

Feature 8, runner 14 and independent analytic 3 focused contracts passed;
overlapping development reruns are not added. Static model/Jacobian coverage
contains 476 scalar checks, not 476 tests. Prephysics setup mistakes and their
corrections are preserved: ambiguous XML paths/body IDs, pytest ROS-plugin
collection, optional legacy source registration, and unit-fixture metadata.
The real command smoke used captured initial trim/gain data without physics:
N matched within 1e-12; C/P zero-contrast output was byte exact. This is not a
full-repository test-suite or independent gain-design validation claim.

The compact evidence includes exact executed source, separately labeled later
reading/curation source, closed reports, setup history, plots and QA. Videos
were fully decoded (326 full + 161 focus frames). Four PDF source PNG pages
were visually reviewed; PDF structure was checked, without a rasterized-PDF
visual claim. The dense archive and portable reading ZIP remain local:

- `results/I111-coordinated-terrain-preview-full-evidence-20261129.tar.gz`
- `results/I111-coordinated-terrain-preview-review-20261129.zip`

The full archive includes registered external input files separately; it does
not package the simulator environment or entire earlier campaigns. Follow
[reproduction instructions](../REPRODUCE.md) and the curation manifest before
restoring source paths. Earlier studies and their bundles remain unchanged.

[Curation receipt](curation_receipt.json) binds 363 compact files (6,426,536
bytes), 354 exact source/metadata members (1,083,570-byte archive), and the
2,878-member full local archive (185,048,098 bytes). All archive members were
verified, including 42 external inputs totaling 26,625,763 bytes. Frozen
executed source, development/later source and the later curator are labeled
separately. Final-schema path/QA checks in the curator were corrected before
its first invocation; earlier curator source and the correction notes remain
in `evidence/analysis/curator_review_stage01/`. No physical retry occurred.

[Validation](validation.json) and the external `reading_bundle_receipt.json`
cover the final selected reading ZIP, links, source members and current context.
The later [packaging script](package_review.py) changes no experiment or metric.
