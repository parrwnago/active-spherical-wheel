# I-102 — minimum-demand fallback when reference scaling is infeasible

**Status: three completed physical runs, independently verified, with completed
PDF/video evidence. Candidate M is rejected.**

## Completed outcome

Fresh N and R each reproduce all79 original I-91 and I-95 R fields,
respectively. N/R/M each complete45s with9001 recorded states and no physical
failure. M changes only the declared no-feasible-scalar branch. It improves
R's later acceleration but loses most of R's earlier path benefit.

| Full45s straight−1 metric | Native N | Original R | Minimax M |
|---|---:|---:|---:|
| Moving path peak, mm | 151.01 | 68.62 | 142.80 |
| Moving path RMS, mm | 39.53 | 17.70 | 37.63 |
| Timed error peak, mm | 154.75 | 68.89 | 146.48 |
| 50ms3D acceleration peak, m/s² | 4.613 | 6.740 | 4.704 |
| Total angular speed peak, rad/s | 1.480 | 1.575 | 1.129 |
| Clipped-command exposure, s | .145 | .095 | .030 |
| Final2s goal distance maximum, mm | 10.62 | 1.51 | 15.15 |
| Final2s XY speed maximum, mm/s | 46.56 | .108 | 48.06 |
| Final2s total angular speed maximum, rad/s | .2961 | .0821 | .3422 |

M fails two unchanged I-95 R paired checks: path peak142.80mm exceeds the
75.51mm benefit threshold, and final angular speed.34222rad/s exceeds the
paired.330998rad/s limit. Its acceleration4.704m/s² passes the unchanged5.074
paired limit that R fails. Original I-91 criteria still reject M for final
position/speed/balance and full rotation; R fails rotation alone. Lower command
demand does not guarantee better tracking or stopping.

The saved-R-state minimax audit remains valid:19 infeasible rows include18
material scalar changes, all independently checked against a linear program.
Worst native-fallback normalized peak15.019 reduces to worst minimax2.229;
the largest same-state reduction is12.953. All remain explicitly checked for
actual feasibility. On the **new M trajectory**, six infeasible rows remain.
All six choose zero travel-reference fraction:20.435,20.440,20.580,20.585,
20.590 and20.595s. Their same-state native/minimax normalized peaks are
7.914/1.569,2.772/1.053,4.867/2.476,3.179/1.954,2.485/1.493 and1.964/1.034.
They reduce demand but still exceed1. A separately registered
[metadata clarification](../../../../results/reference_minimum_violation_20261129/evaluation/fallback_metadata_stage01/report.json)
preserves the frozen primary report unchanged: its `fallback_summary.scales`
stores the first/last **overall recording** fractions[1,1], not fallback-only
fractions or their range. Do not infer native fraction1 during the fallback.
Fresh R/M first differ in command at20.435s and state at20.440s. The later
32.12s behavior therefore compares different closed-loop histories, not two
commands applied to the same late state.

**Decision:** preserve M as a negative result; no default or broader trial.
The native fallback was a real optimization deficiency, but repairing this
instantaneous objective does not solve the physical departure. Avoid treating
the objective's improved value as the application success criterion.

## Evidence and source qualification

[Primary report](../../../../results/reference_minimum_violation_20261129/evaluation/completed_stage01/report.json),
[full-route plot](../../../../results/reference_minimum_violation_20261129/evaluation/completed_stage01/full.pdf).
Read the [combined straight-path findings PDF](../../../../results/reference_minimum_violation_20261129/analysis/findings_stage01/I100-I102-straight-diagnostic-findings.pdf).
Watch [N/R/M full45s,2×](../../../../results/reference_minimum_violation_20261129/publication/full_stage03/straight_N_R_M_full_2x.mp4)
or the [fixed20–33s event,1×](../../../../results/reference_minimum_violation_20261129/publication/event_stage02/straight_N_R_M_event_1x.mp4).
The campaign seal contains1992 files, SHA256
`cb267bd2482633900fad391b93a00212a49df2dfb3d972cd37570f5552962820`;
protocol
`ae8edd9bf310ffda85a0a98d2fce24ddddb5246e84f928569ef1c7de4646ecb3`;
primary report
`628d5e11f8373f08df362d52d8f2c27a452118dde39a65881071cc9191c3a569`.
Twenty-nine combined feature/runner/primary contracts and three environment
preflights pass; the independent LP audit is separate from those counts.
Final feature stage02 corrects only the projected-feasibility diagnostic before
physics; the original stage01 is retained. It changes no minimax command/math.
Independent numerical verification agrees on864 comparisons, maximum difference
8.88e−16, including the same two failed M gates. All three13,000-solve diagnostic
traces match their2,600 actual held control intervals. The six M fallback
objectives independently match linear programs with zero discrepancy. These
are scoped checks, not a repository-wide suite. All451 full and261 event frames
decode; actual goal35–45s and45s unheld are retained. The first full render was
externally interrupted at frame200(exit252) and remains preserved. Its exact
source/cuts retry closes in full_stage02. Encoded QA then catches a cloned
caption incorrectly naming shaft+0.9rad, although source/settings/data are
straight−1rad. Preserve those renders. A caption-only correction rerenders
identical cuts in full_stage03/event_stage02, SHA256 respectively
`6cddc426b70f9368117ea2f4ea3c4bf479c0898e3aca3740030354a2e207be91` and
`53ea30b751df1558712d2db24ea48e2203fbef4ceada32dad7f1b601f3558022`.
Four-body/111-geometry and per-arm clocks/held semantics pass.

Display selection is fixed before M outcome reads. Initial display source
registration is before its array reads but after physics; the caption correction
is honestly registered after those earlier reads. An intermediate registration
mistakenly claims stale before-array chronology; the corrected stage03 explicitly
qualifies it, with the earlier record preserved. Do not describe corrected
media as prephysics. Neither physical data nor metrics change with these
display/setup corrections.

## Original question

I-100's removal of later belt feedback only modestly reduces the departure.
I-101 rejects an algebraically equivalent rewrite. Return to a different
upstream issue: I-95 R explicitly restores the native joint-rate request when
no scalar reference fraction can fit the current pre-sync actuator box.

## Declared change

Keep the same original R module/adapter, actual reference/cache behavior,
gain/error construction, actuator limits and20/s recovery rule whenever a
feasible scalar interval exists. Change only the **infeasible** branch.

For native command decomposition `u(a) = base + a * direction`, choose
`0 <= a <= 1` to minimize `max_i abs(u_i(a)) / bound_i`. If multiple minimizers
exist, choose the largest fraction. The ten signed normalized affine lines
form a convex piecewise-linear envelope; endpoints and pairwise intersections
provide a finite exact candidate set, up to explicitly recorded roundoff.
Including native `a=1` means the minimized normalized peak cannot be worse
than the native candidate within numeric tolerance.

This fallback prioritizes the current minimum violation over the reference
recovery ceiling, with any override logged. Keep the infeasible flag and actual
projected command visible: a best peak above1 remains infeasible and final
clipping remains necessary. No new effort weight, motor rating, timing window,
gain retune, Z mask or claim of globally constrained LQR is introduced.
Changing the chosen fraction changes subsequent limiter and physical history;
the saved-state audit is not a forecast of the new trajectory.

## Comparisons, frozen before physics

First register an existing-R-state merit audit and independent minimax check.
If the fallback materially differs, freeze N/R/M full45s straight -1.0rad,
yaw113°, original I-91 Gazebo Classic/DART B060/gains/design, joint caps
[1.5,.6,.6]N m and experimental belt operating caps.60m/s,5/1ms, free heading.
Fresh N must reproduce all79 original I-91 fields; fresh R must reproduce all79
historical I-95 R fields before M. Use one1ms capture20–33s per arm, covering
the reference burst and later32.12s acceleration concern. All online contact
information remains inferred; solved contacts are diagnostic-only.

Retain the original I-95 R benefit/nonregression criteria unchanged, including
local path peak<=50% of N, paired acceleration and final goal/full-rotation
checks. Report all original I-91 full-route criteria separately. No parameter
sweep, source alteration after freeze, automatic broader launch or default
promotion. No physical I-101 trial is added to the experiment count.

Local evidence root: `results/reference_minimum_violation_20261129/`.

## Preserved reading and reproduction evidence

[Compact evidence](evidence/), [file hashes](manifest.json),
[exact source archive](exact_sources.tar.gz), and
[curation receipt](curation_receipt.json) preserve the saved-state merit audit,
all frozen physical sources, independent LP/trajectory verification, failed media
attempt and final caption correction as distinct stages.
The [portable review ZIP](../../../../results/I102-minimum-violation-reference-review-20261129.zip)
contains both corrected videos, the combined I-100/I-101/I-102 findings PDF and
numeric reports. Its exact [member hashes](review_bundle_receipt.json) are recorded.
The full local archive is
`results/I102-minimum-violation-reference-full-evidence-20261129.tar.gz`.

The two I-101 saved-data audits are preserved separately under
[reference-scope-audit](../reference-scope-audit/README.md); they add no physical
case. Reproduction requires the original terrain/environment and I-91/I-95 R
baseline inputs. Use the preserved `runner/run_case.py` CLI and frozen protocol
for fresh N, R and M into a new campaign, keeping original outputs intact.
For a numeric-only repeat, invoke `verification/verify.py --native <N> --reference <R> --candidate <M> --output <new directory>`.
The saved-state scalar audit source and independent LP checks are retained with
their original registrations. Dense physical arrays remain in the full local
archive rather than the compact tracked copy.
