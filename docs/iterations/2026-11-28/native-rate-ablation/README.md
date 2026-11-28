# I-87 — native desired angle with a rate-only feedback ablation

Status: **completed one fresh N/R pair; STOP_CANDIDATE, baseline retained.**
The rate-only candidate returns to acceptable path motion 1.260 s earlier but
creates a much larger local speed/acceleration transient. No default changes.

- [Close local comparison,104.9–108 s at0.5x](../../../../results/native_rate_ablation_20261128/publication/video_stage01/native_vs_rate_104p9_108_slow.mp4)
  · [Recovery through the goal hold,99.5–133 s at1x](../../../../results/native_rate_ablation_20261128/publication/video_stage01/native_vs_rate_99p5_133.mp4)
- [Local comparison plot](evidence/evaluation/completed_stage01/local_response.png)
  · [Full recovery plot](evidence/evaluation/completed_stage01/comparison.png)
  · [Two-page PDF](evidence/evaluation/completed_stage01/comparison.pdf)
- [Primary report and all74 checks](evidence/evaluation/completed_stage01/report.json)
  · [Terminal rotation addendum](evidence/evaluation/terminal_completed_stage01/report.json)
  · [Same-state intervention audit](evidence/runner/intervention_audit_stage01/report.json)
- [Shareable video/report/context ZIP](../../../../results/native_rate_ablation_20261128/curation/visual_bundle_stage01/I87-native-rate-ablation.zip)

Left is N, right R; both use0.60 m/s belt operating limits. The candidate's
largest spike occurs earlier than the native peak at105.745 s. Compare the
entire local clip, not only that later frame. The recovery movie includes the
full ten-second goal hold. MuJoCo displays recorded Gazebo/DART poses only.

## Result

Both Gazebo/DART arms complete133 s without physical failure. Fresh N exactly
reproduces all79 B060 arrays across26,601 rows. R preserves all79 fields through
105.4 s; first byte-level applied difference is105.405 s, with state/observer
history identical through that command row. Later states and contact histories
can differ; this is not an identical-disturbance replay after branching.

| Measure | Native N | Rate-only R |
| --- | ---: | ---: |
| Primary first2 s recovery entry | 117.675 s | 116.415 s |
| Remains in path-motion bands from entry through133 s | Yes | Yes |
| Focus velocity-error peak | 107.139 mm/s | 278.145 mm/s |
| Focus velocity-error RMS | 48.161 mm/s | 75.253 mm/s |
| Focus50 ms wheel-centre acceleration peak | 0.806 m/s² | 5.987 m/s² |
| Full50 ms acceleration peak | 4.640 m/s² | 5.987 m/s² |
| Full XY speed peak | 0.25727 m/s | 0.29402 m/s |
| Moving timed XY RMS | 23.362 mm | 23.063 mm |
| Full timed XY peak | 72.167 mm | 69.021 mm |
| Actual-bound clipping duration | 0 s | 0 s |

Focus is105.4–106.1 s; acceleration is the norm of the recorded wheel-centre
3D velocity change over50 ms, not an instantaneous acceleration sensor output.
The four failed checks are full acceleration, focus velocity residual, full XY
speed and final-quarter acceleration. **70/74 checks pass**, including the
primary one-second benefit and uninterrupted recovery conditions. The failed
nonregression checks prevent acceptance. Completion is separate from acceptance.
Primary entry uses the existing full post-anchor benchmark, including later
terrain encounters; the1.260 s difference is not an isolated impulse-response
latency measured from105.525 s.

The release window106.3–108 s improves in path, velocity, desired-up error,
spin and50 ms acceleration. Preserve these partial benefits: the result is
faster durable return and a sharper local transient, rather than no effect.
The intervention is not adopted and no parameter tuning/retry follows it.

A separately registered, descriptive131–133 s addendum finds both arms meet
position, speed and native-up settling bands, but both fail the strict spin
band. Maximum residual world-Z spin changes6.095→6.591 degrees/s. Primary
path-motion recovery does not mean complete rotational settling. The extra
tail report changes no registered acceptance threshold or decision.

## Question and isolated change

I-86 found that the larger velocity excursion occurred while the native
desired-up direction changed, although desired angular velocity remained zero.
The momentum observer matched the physical wrench, one shell patch carried
the load and commands were unsaturated. That narrows a control question without
establishing its cause: does the angular-rate convention contribute to the
recovery transient?

Native N and candidate R use the same unmodified desired-angle rule at their
respective current states. R supplies only an angular-velocity reference to
terrain feedback. From consecutive native desired-up vectors u0/u1 separated
by 5 ms, compute the minimal rotation rate:

```text
axis = u0 cross u1
angle = atan2(norm(axis), u0 dot u1)
omega_world = angle / dt * axis / norm(axis)
omega_body = actual_body_rotation.T @ omega_world
```

Coincident up vectors give zero. Antipodal/nonfinite inputs fail explicitly.
Cap the raw rate at 60 degrees/s, an assumed simulation setting. Apply a
quintic 0.1 s rise over105.4–105.5 s, full weight through106.2 s and a quintic
fall to zero at106.3 s. Track history throughout the run; use past/current
references only. This is a backward interval-average rate, not a prediction.
It adds no spin about desired up and does not differentiate carried actual yaw;
the resulting world-Z component need not be zero.

Only feedback velocity slots3:6 change. Native angles, current normal, holding,
gain/drive routing, rolling reference and preparation algorithm remain native.
Restore the native cached dropout velocity reference after feedback, preventing
the injected rate from leaking into rolling references. Unaffected feedback
arguments and references are byte-guarded. Changed motion may naturally change
later observer, allocation and preparation outputs; those are not direct
additional interventions. Direct rate output is exactly zero outside the window.

## Fixed comparison and acceptance

One fresh full133 s Gazebo/DART N/R pair, original I-76 rough-stress Mars
figure-eight, shaft start -1 rad, yaw158 degrees. Keep the original0.30-based
configuration/gain bank and use the I-82 B060 physical/mirror operating belt
limits0.60 m/s, with motor bounds[1.5,0.6,0.6] N m. No camera, heading helper,
retiming or extra estimator. Exact simulated body state is allowed; physical
contacts/terrain never enter the rate policy.

Fresh N must reproduce all79 old B060 precision arrays over26,601 rows before
R launches. R must preserve all79 inactive-prefix fields through105.4 s and
state/observer history through its first changed applied command. First exact
and meaningful command differences must not be confused; tiny native-target
changes can introduce very small differences before the known unloading event.

Primary recovery retains the corrected I-85/I-83 criteria: intended-section
path distance≤20 mm, spatial nominal velocity residual≤20 mm/s, native-rule
desired-up error≤2 degrees and absolute tilt≤15 degrees. Require at least
one-second earlier first2 s entry, no later bad sample through133 s, meaningful
action and fixed tracking, attitude, spin, acceleration and clipping
nonregression. The native angle rule is used at each arm's current state;
same-clock N targets do not replace candidate-native targets.

Focus105.4–106.1 s and release106.3–108 s have separately reported diagnostics.
Four nominal-progress quarters check turning/trajectory sections of this one
figure-eight, not independent turn trials or broader trajectory coverage.
Local benefit cannot substitute for the primary criterion. One candidate only,
with no outcome-dependent tuning/retry or automatic default promotion.

This differs from I-43, which also smoothed/changed desired angles. Its mixed
results remain relevant; this experiment isolates the rate convention alone.

## What this establishes and what remains open

The rate convention materially changes this closed-loop response. It does not
establish that the native zero-rate convention is a bug or the unique cause of
the original excursion. A target derived from current inferred support is
endogenous: differentiating it adds another feedback path, rather than an
independent planned-motion feedforward signal. Here that path changes both
the subsequent target motion and the balancing response.

R's applied angular reference reaches60 degrees/s with four active-window raw
cap events. A same-state algebra audit verifies the added PRE-synchronization
LQR contribution equals K_omega times omega. Peak channel contributions are
[3.209,2.034,1.029,0,0] in N m/N m/N m/m/s/m/s. These partly cancel other
terms; actual summed requests remain unsaturated. They are not actuator-limit
violations and not independent physical causal effects of each feedback term.
Native angle arguments, nonangular references and dropout caches remain
unchanged; direct added rates are exactly zero outside the window.

Keep native LQR/momentum observer/feedforward selected. The useful research
target is the balance-motion tradeoff and its damping/feasibility, with
multi-contact expansion still deferred for the I-86 single-patch event. Do
not infer that a smaller blend or another reference shaper is validated by
this one trial. I-43's earlier mixed shaped-angle/rate results remain relevant.

## Registration and evidence

Physics registration SHA256
`050f4aa894cfca53d1804c97d6d0baafeb8ac7a1a5d59d66a4be615aabea77cd`
binds107 sources/73 inputs before physics. N/R observed process exits are zero;
the closed seal binds1,508 outputs, SHA256
`b1be4d5d8d588152b7008c35941ca9049920967af75553bd6390d5c00a50bc54`.
Thirteen unique policy/hook/prefix contracts pass in the actual Gazebo Python
environment; six synthetic scoring, six independent and five presentation
contracts have separate scopes. The last two presentation contracts add close
shared-camera framing and seal metadata compatibility to the earlier three;
repeated stages are not summed.
These are not a full repository suite.

Raw runs, exact source and recorded commands are under
`results/native_rate_ablation_20261128/`. Independent verification/rendering
source is registered separately before its first array read. Independent
reconstruction matches64 signal arrays, ten predicate arrays,1,610 numerical
leaves and all gates; an independent terminal check matches20 arrays/58 leaves.
These are overlapping verification scopes, not additional physical trials.

An initial preview command used the wrong protocol filename and failed before
array reads. A renderer seal-key compatibility mismatch was corrected in a new
stage03 source after preserving stage02/setup receipts. These changes affect
presentation metadata only; policy, scores and physical runs are unchanged.

To reanalyze closed evidence without new physics, restore original source and
data paths from the archive inventory and use a new output directory:

```bash
.venv/bin/python results/native_rate_ablation_20261128/evaluation/evaluate.py \
  --runs results/native_rate_ablation_20261128/campaign/runs \
  --registration results/native_rate_ablation_20261128/protocol/frozen_stage01/registration.json \
  --seal results/native_rate_ablation_20261128/campaign/outputs_sealed.json \
  --output results/native_rate_ablation_20261128/evaluation/NEW_REVIEW
```

The recorded launcher executes new physics and is unnecessary for saved-data
review. The installed simulator environment is separate from the raw archive.

[Compact manifest](evidence/manifest.json) binds120 files plus its manifest;
the exact source archive has128 independently verified members. The
[full local raw archive](../../../../results/native_rate_ablation_20261128/curation/raw_evidence_stage01/i87_full_evidence.tar.gz)
contains2,298 size/SHA-verified project members,306,130,286 bytes, SHA256
`317bf07b9a4187b64741e192adcd67ea53131996d5c288259b4498d63c94dffd`.
[Inventory](evidence/curation/raw_evidence_stage01/inventory.json),
[external prerequisites](evidence/curation/raw_evidence_stage01/external_prerequisites.json)
and [verification](evidence/curation/raw_evidence_stage01/verification.json)
identify original restoration paths. The visual ZIP includes both movies,
current compact evidence, iteration log and standalone context revision22;
older linked history requires the repository.
