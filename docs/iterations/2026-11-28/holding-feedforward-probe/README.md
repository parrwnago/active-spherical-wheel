# I-89 — isolate changing holding feedforward after the terrain disturbance

Status: **completed causal diagnostic; baseline retained. No controller change adopted.**
Holding the earlier support-torque contribution for 100 ms slightly worsens
immediate velocity recovery. The later local peak barely changes.

- [Side-by-side video,105.4–106.3 s at0.2x](../../../../results/holding_feedforward_probe_20261128/publication/completed_stage01/native_vs_holding_105p4_106p3_0p2x.mp4)
- [Plain-language findings PDF and plots](evidence/curation/summary_stage02/I89-holding-feedforward-findings.pdf)
  · [Local response plot](evidence/analysis/completed_stage01/holding_response.png)
  · [Force/command plot](evidence/analysis/completed_stage01/force_and_command_ledger.png)
- [Primary report](evidence/analysis/completed_stage01/report.json)
  · [Independent report](evidence/verification/completed_stage01/report.json)
  · [Visual review](evidence/publication/completed_stage01/visual_review.json)
- [Teammate video/evidence/context ZIP](../../../../results/holding_feedforward_probe_20261128/curation/visual_bundle_stage02/I89-holding-feedforward-diagnostic.zip)

## Result in plain words

The terrain disturbance happens in both runs. Keeping the old holding torque
for a moment does not stop the ensuing motion; at the end of the hold it makes
the velocity error a little larger. Once native updates resume, both responses
are very close. These data do not support freezing holding feedforward as the
recovery fix. They also do not establish the complete cause of the remaining
balance motion or clear every later holding update.

Both 106.5 s prefixes complete without physical failure. Fresh N reproduces
all 79 old B060 fields across 21,301 rows; all raw I-86 arrays match except caller
metadata. H preserves all fields through 105.535 s and state/observer/physical
contact history through the first changed input at 105.540 s. The initial
105.525–105.530 s unload/reload and first reaction are identical. Twenty window
commands are eligible; actual held commands are N 0/H 20, with entry identical,
so the first possible effect begins on the second command.

| Measure | Native N | Holding cache H |
| --- | ---: | ---: |
| Pre-release velocity tracking error | 41.650 mm/s | 45.681 mm/s |
| Pre-release intended path distance | 5.9894 mm | 5.9798 mm |
| Pre-release native desired-up error | 0.61527° | 0.60245° |
| Active 100 ms wheel-centre X-velocity change | −39.687 mm/s | −43.886 mm/s |
| Active 100 ms whole-COM X-velocity change | −12.699 mm/s | −14.224 mm/s |
| Later local velocity-error peak | 107.139 mm/s at 105.745 s | 106.553 mm/s at 105.740 s |
| Later native-up-error peak | 1.25829° | 1.26134° |
| At106.3 s velocity error | 8.4056 mm/s | 8.3017 mm/s |

Primary endpoint 105.635 s is BEFORE release acts. H−N wheel-centre velocity
is [−4.199,+1.297,+0.246]mm/s and whole-COM velocity
[−1.524,+0.779,+0.509]mm/s. The extra X change is10.6% of N's active-window
X change, in the direction of worse immediate velocity error. Path difference
is only −0.00954 mm, below the predeclared 0.2 mm descriptive floor; native-up
improves 0.01282°. The velocity changes exceed their reporting floors. These
floors are descriptive, not acceptance or significance tests. The small later
peak reduction0.586 mm/s and tail differences must not replace the pre-release
endpoint or be presented as faster full-route recovery.

## What the command/force checks establish

At the first changed command, the only request difference is support
[+0.00031436,+0.00109393,0,0,0] in the five command units. State, gains and
feedback error are common; applied difference equals support difference.
Transition, heading, fade and clipping contributions are zero in both arms
throughout the active window. No clipping occurs in the captured interval.

By 105.630 s, the live LQR responds to the changed state. H−N support is
[+0.023101,+0.037616,0]N m; LQR is [−0.020907,−0.032644,−0.007204]N m,
leaving actual torque difference[+0.002194,+0.004972,−0.007204]N m.
Feedback compensates much of the stale support contribution. These cancelling
terms are command accounting, not independent physical cause percentages.

An independent saved-state reconstruction passes 162 array comparisons across
289,188 scalar values, maximum discrepancy8.26e−13. The native support formula
agrees within3.33e−16. Force-plus-gravity versus whole-COM momentum closure RMS
is 0.294/0.296 mN for N/H. Force×1 ms is sampled quadrature, not an exact solver
impulse export. Physical contacts remain offline evaluation inputs. The video
uses recorded Gazebo/DART poses, MuJoCo display only, one fixed shared camera;
all181 frames decode and the endpoint/force/speed frames were inspected.

Twelve runner, six primary-analysis, six independent-verification and four
media contracts pass:28 selected contracts across four files, not the full
repository suite. Repeated source-stage checks overlap and are not added.
Keep the untested method-binding correction, exact tested runner stages,
pre-array verifier horizon check, media schema correction, and presentation-only
PDF layout revision. None is an outcome-tuned controller retry. No second
physical pair, new estimator, gain change or default promotion follows.

## Question and comparison

Does the changing holding-feedforward contribution materially drive the later
velocity excursion? This is a causal diagnostic, not a proposed permanent
feedforward freeze. Earlier I-87/I-88 rate-reference candidates remain rejected.

Use one fresh native N and one diagnostic H from a full reset, preserving the
original figure-eight prefix, shaft start -1 rad, yaw 158 degrees and rough-stress
Mars terrain. Both stop at106.5 s; the original timed reference is133 s. Keep
original 0.30 m/s design/gains and I-82 B060's0.60 m/s operating belt limits.
The simulator is Gazebo/DART. Exact simulated body state is available; contacts,
loads and normal supplied to the controller remain inferred. Physical contact
forces and map geometry are offline evaluation inputs.

H caches the actual nonzero native holding-torque vector at 105.535 s and holds
only that contribution over [105.535,105.635) s. The entry command is identical
by construction. Native normal, desired angle, LQR gains/feedback, momentum
observer, rolling references and preparation stay live. The vector is the
PRE-sync/fade/final-clipping support contribution at the native 1.0 multiplier;
downstream transformations remain recorded. This is not an independently held
physical motor component or a zero-feedforward test.

Primary comparison: recorded state at 105.635 s before the release command
acts. Compare active-window wheel-centre and whole-COM motion, native-up error,
path distance, actual commands and contact forces. Report release 105.635–106.0 s
and tail 106.0–106.3 s separately. There is no full 133 s settling or accepted-fix
claim. Fixed descriptive floors 0.2 mm/s,0.2 mm and0.01 degree are engineering
reporting conventions, not calibrated noise or statistical significance.

## Evidence and scope

Source and rules are frozen before new physics. The native prefix must match
all 79 original B060 fields over 21,301 rows, apart from the explicit final
unheld-command flag; its raw1 ms samples must match I-86. H must preserve all
fields through the anchor and state/observer through the first changed applied
command. Capture consists of 1,300 solves/260 control holds per arm over
105.0–106.3 s, with 5 ms feedback. Reduced wheel velocity with worse balance
would not establish better recovery.

The inherited read-only native-feedback guard previously invoked support_torque
a second time. A declared result-owned guard retains gain/native-angle/XY
checks and validates the actual single support result. An independent verifier
reconstructs the native support formula using the exact copied callback inputs.
Production/default files and old experiment sources are unchanged.

The copied inner route labels and pre-validation parity flag are historical
metadata. Final outer outcomes, parity receipts and closed seal are authoritative.
Both physical horizons must also be independently checked. Setup-source fixes,
including the pre-test method descriptor correction and pre-array media/schema
corrections, remain preserved rather than relabeled as earlier tested versions.

## Reproduction

Restore archived files to their original paths, use the existing Gazebo/DART
and analysis environments, then run from the project root. Existing stages
refuse overwrite; a reproduction needs a fresh named stage/registration.

```bash
.venv/bin/python results/holding_feedforward_probe_20261128/protocol/register.py
.venv/bin/python results/holding_feedforward_probe_20261128/protocol/launch.py
.venv/bin/python results/holding_feedforward_probe_20261128/protocol/seal.py
.venv/bin/python results/holding_feedforward_probe_20261128/analysis/analyze.py --runs results/holding_feedforward_probe_20261128/campaign/runs --seal results/holding_feedforward_probe_20261128/campaign/outputs_sealed.json --output results/holding_feedforward_probe_20261128/analysis/completed_stage01
```

## Preservation

Git includes97 compact evidence files plus their manifest, with an exact
123-member source/diagnostic archive. The sources distinguish frozen physics,
analysis/verification registrations, prior tested stages and final presentation
helpers; they do not relabel older trials as current source.

The local full-evidence archive is
`results/holding_feedforward_probe_20261128/curation/raw_evidence_stage01/i89_full_evidence.tar.gz`:
1,955 regular members,271,258,176 bytes, SHA256
`903ba446d73859a20f4c38d1e5b720c66d01f855f69034a35b76ab288036ffe9`.
Every archived member's size/hash is verified. It includes exact physical
outputs and original-path source/data/model prerequisites; the installed
Gazebo/MuJoCo/Python environments are separate. Later human-facing formatting
updates live in this compact record and the video/context ZIP.

The movie is local, not tracked by Git; the named ZIP above supplies it with
this narrative, PDF, plots, compact reports, iteration history and revision24
ChatGPT context. Preserve the bundle's folders for relative links. The movie
is a4.53 s slow-motion view of0.9 physical seconds; it is not a full-trajectory
performance video. Its nearly identical motion reflects the small measured
differences. The primary frame shows the state before the queued release
command acts; its prior-held command row records the input that produced that
state.

Compact packaging stage01 included two large raw preview JSON files. Its full
snapshot is retained locally; the final compact export excludes those repeated
raw arrays while keeping preview/count receipts. Physics, analysis and results
are unchanged. The final source archive records the corrected packaging helper.
