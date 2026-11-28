# I-88 — limit changes in the added angular-rate reference

Status: **completed; STOP_CANDIDATE,77/79 checks pass. Baseline retained.**
S blunts the rejected I-87 rate trial's sharp transient and improves a later
sustained-recovery benchmark, but immediate local recovery is essentially
unchanged from baseline. Local velocity and terminal-spin gates still fail.

- [Local N/S video,104.9–108 s at0.5x](../../../../results/slew_limited_rate_20261128/publication/video_stage01/native_vs_slew_104p9_108_slow.mp4)
  · [Recovery through the goal hold,99.5–133 s at1x](../../../../results/slew_limited_rate_20261128/publication/video_stage01/native_vs_slew_99p5_133.mp4)
- [Local comparison plot](evidence/evaluation/completed_stage01/local_response.png)
  · [Full recovery plot](evidence/evaluation/completed_stage01/comparison.png)
  · [PDF](evidence/evaluation/completed_stage01/comparison.pdf)
- [Canonical report and79 checks](evidence/evaluation/completed_stage01/report.json)
  · [Same-state rate/command audit](evidence/runner/intervention_audit_stage01/report.json)
- [Independent reconstruction](evidence/verification/completed_stage01/report.json)
  · [Historical-context check](evidence/verification/context_completed_stage01/report.json)
- [Shareable video/report/context ZIP](../../../../results/slew_limited_rate_20261128/curation/visual_bundle_stage01/I88-slew-limited-rate.zip)

Video left is fresh N, right fresh S; both use0.60 m/s operating belt limits.
The candidate peak occurs earlier than the native peak. The encoded105.675 s
frame shows149.4 mm/s, close to the actual150.457 peak at105.680 s. Both streams
decode fully:125 local frames and336 recovery frames including the ten-second
goal hold. Named4-body/111-geom checks pass. MuJoCo displays recorded Gazebo/
DART poses only, with one fixed shared camera per clip.

## Result and the distinction between recovery measures

Both fresh N/S runs complete133 s without physical failure. N reproduces all79
original B060 fields across26,601 rows. S preserves21,081 prefix rows through
105.4 s and state/observer through first changed applied command105.405 s.
All reference-boundary, final-world-slew and endpoint checks pass.

| Measure | Fresh native N | Historical I-87 R | Fresh slew-limited S |
| --- | ---: | ---: | ---: |
| Primary first2 s durable entry | 117.675 s | 116.415 s | 115.685 s |
| First continuous1 s local recovery entry | 106.005 s | 105.865 s | 105.995 s |
| Focus velocity-error peak | 107.139 mm/s | 278.145 mm/s | 150.457 mm/s |
| Focus velocity-error RMS | 48.161 mm/s | 75.253 mm/s | 56.792 mm/s |
| Focus50 ms wheel-centre acceleration peak | 0.806 m/s² | 5.987 m/s² | 1.980 m/s² |
| Full50 ms acceleration peak | 4.640 m/s² | 5.987 m/s² | 4.640 m/s² |
| Moving timed XY RMS | 23.362 mm | 23.063 mm | 23.000 mm |
| Full timed XY peak | 72.167 mm | 69.021 mm | 68.221 mm |
| Terminal world-Z spin maximum | 6.095 degrees/s | 6.591 degrees/s | 6.569 degrees/s |

Historical R is not a third fresh run. Its cached signals/report match the
old manifests and its original decision remains unchanged.

N/S both remain in the primary path-motion bands from their first2 s entry
through133 s. The1.990 s gain is the full post-anchor benchmark, including
later terrain/history changes; it is not1.99 s faster isolated recovery from
the105.525 s disturbance. The fixed local ledger finds S first threshold
return105.765 s, followed by reexit105.810–105.960 s. First continuous1 s
recovery is only0.010 s earlier than N. Keep this qualification beside the
larger late-benchmark improvement.

The two failed gates are focus velocity peak150.457 versus allowed127.853
mm/s and terminal spin0.114645 versus allowed0.111689 rad/s. Both arms pass
position, speed and native-up settling bands and fail the strict spin band.
The new terminal nonregression gate catches a tail change hidden by unchanged
earlier full-run maxima. No actual clipping occurs. No parameter tuning/retry
or default promotion follows this one candidate.

The limited reference itself behaves as designed: peak24.124 degrees/s,
maximum sampled WORLD slew150 degrees/s², exactly zero outside/end, with108
projection-limited active rows. Its maximum current-up component is0.001247
rad/s; it is reported, not asserted zero. Body-coordinate slew reaches151.37
degrees/s² because the body frame turns; the WORLD bound passes.

The same-state PRE-sync K_omega*omega peaks[1.251,0.740,0.369,0,0] in torque/
torque/torque/belt-speed/belt-speed units. The5 ms decomposition into rate
change and gain change closes to2.88e-16. Actual shaft command-step peak falls
0.1169→0.0926 N m, while shell-A peak rises0.0186→0.0576 N m. A bounded angular
reference does not bound every motor-command step or actual acceleration.

Retain the baseline. The method reduces the previous rate trial's abruptness
but does not establish an accepted immediate recovery improvement. Preserve
the later-benchmark/position benefits and the remaining local/spin regressions;
do not interpret77/79 as acceptance or silently relax the failed gates.

## Question and the new method

Can a gentler rate-only reference retain the earlier durable return without
I-87's velocity/acceleration regression? Keep the native desired-angle rule,
momentum observer, current support inference, holding feedforward, gains and
rolling/preparation algorithms unchanged.

The added reference is **desired platform angular velocity in LQR feedback**,
not a direct motor-speed command. Native rolling joint/belt references remain
protected. No camera, terrain truth, contact-truth input, heading helper or
retiming is added.

Retain I-87's causal minimal rotation between consecutive native desired-up
vectors, 60 degrees/s raw cap and0.1 s quintic weighted target inside
105.4–106.3 s. Change how that target reaches feedback: keep a state in fixed
world coordinates and choose the closest feasible rate at each5 ms command.

```text
g[k] = I-87 weighted raw desired-up rate at the current S state
d = a_max * dt
r[k] = min(omega_max, a_max * nominal remaining time to106.3s)

w[k] = nearest point to g[k] satisfying BOTH:
       norm(w[k] - w[k-1]) <= d
       norm(w[k]) <= r[k]
```

Use an analytic two-ball intersection projection, not an iterative live solver.
With a_max150 degrees/s² and dt5 ms, the final world-reference change is at
most0.75 degrees/s per command. The second ball ensures enough room to return
to exactly zero at106.3 s; stopping the intervention cannot silently bypass
the release bound. Nominal ticks remove accumulated-clock endpoint ambiguity.

This bounds sampled changes of the added world reference. The reference is
held between commands; it is not a continuously differentiable signal or a
guarantee about actual robot/motor acceleration. Body-coordinate differences
can be larger while the body rotates. The60/150 settings are prospective
simulation assumptions, not hardware evidence or an identified optimum.

Transform the final world rate to the actual body frame for feedback only.
Restore the native dropout-held velocity reference afterward, as in I-87.
The carried world state may have a component about the CURRENT desired up as
it moves; report this rather than claiming exact zero spin. Actual carried
yaw is not differentiated and no heading helper is introduced.

Only the rate is conditioned; the native target angle remains unchanged at
each arm's own current state. This distinguishes the method from I-43's
angle-shaping/rate trial, whose mixed results remain relevant.

## Comparison and prospective decision

Fresh N/S full133 s Gazebo/DART runs use the original rough-stress Mars eight,
shaftstart-1 rad/yaw158 degrees, original0.30-based configuration/LQR gains and
I-82 B060 operating bounds[1.5,0.6,0.6 N m,0.60,0.60 m/s]. Fresh N must
reproduce all79 original B060 fields before S launches. S must preserve all79
prefix fields through105.4 s and state/observer through its first changed
applied command. Later physical contact histories can differ.

Historical I-87 R is a labelled comparison using its sealed raw/cache/report
inputs. It is not a fresh third arm and is not retrospectively regraded.

Reuse I-87's primary≥1 s earlier first2 s path-motion entry, uninterrupted good
states through133 s and full/focus/release/section/clipping nonregression. Add
hard final world-reference slew/end-stop checks. Canonically report the four
131–133 s settling bands, and prospectively require terminal spin maximum
S≤N+max(0.005 rad/s,5%N). This new gate does not change the I-87 decision.
Seventy-nine checks are expected in this iteration. Strict rotational settling
remains separate from primary path-motion recovery.

The clock window is an isolated diagnostic, not a general terrain-event
detector. It starts before the earlier unloading event, so changes can affect
contact timing as well as subsequent recovery. This one configuration and
route do not establish cross-phase or cross-terrain robustness. One fixed
candidate, no outcome-dependent tuning/retry or automatic default promotion.

## Registration and evidence

Physics registration SHA256
`24f2ab0934ed3190d1296751b4aa743996848e57c7d1862bdab093b38a8c0f6d`
binds109 sources/79 inputs before physics. Sixteen unique policy/hook/prefix
contracts pass in the actual Gazebo Python environment; nine primary, nine
independent and five presentation contracts have separate scopes. These are
not a full repository test suite. The independent verifier's source-only
tangency correction adds one contract to the original nine, giving ten final
independent contracts, not19.

Independent verification checks convex-projection optimality through KKT
conditions, without importing/repeating the live policy's branch algorithm.
It also checks actual saved world-reference slew, exact endpoint, body mapping,
native angle/nonangular references and cached-reference isolation. Source is
registered before new-array reads.

Both observed process exits are zero. The closed physical seal binds1,512
outputs, SHA256
`8fadd58daf28dd5dc7e47d46e3f2d74757bb5c657c07ad0dd24adfe996b7b784`.
Independent stage02 reconstruction matches64 signal arrays, ten predicate
arrays,1,562 numerical leaves and all79 decisions. The projection certificate
residual/bound is at most5.01e-16. These verification scopes overlap primary
checks and are not additional physical trials.

Before any new-array read, a source review found ordinary KKT certificates
need a qualification when the two balls are externally tangent. Preserve the
original source/freeze and use stage02's geometric singleton/tiny-lens
certificate plus one synthetic tangent test. Policy, physics and canonical
gates are unchanged. This is a verification correction, not an outcome-driven
controller change or altered experimental result.

Exact sources, raw records and launch commands are retained under
`results/slew_limited_rate_20261128/`. Restore their original paths before
reproduction; use new output directories. The installed simulator environment
is separate from the raw evidence archive.

[Compact manifest](evidence/manifest.json) binds104 files plus its manifest;
the exact source archive has128 independently verified members. The
[full local raw archive](../../../../results/slew_limited_rate_20261128/curation/raw_evidence_stage01/i88_full_evidence.tar.gz)
contains2,285 size/SHA-verified project members,361,349,331 bytes, SHA256
`636040a61c7ece4176176b97829ed9d3573e7da66e7b71d13b0f013d2c2d8e29`.
[Inventory](evidence/curation/raw_evidence_stage01/inventory.json),
[external prerequisites](evidence/curation/raw_evidence_stage01/external_prerequisites.json)
and [verification](evidence/curation/raw_evidence_stage01/verification.json)
identify restoration paths. The visual ZIP includes both N/S clips, current
compact evidence, iteration record and standalone context revision23; older
linked history requires the repository.

To inspect closed evidence without new physics, restore original paths and
use a new analysis output directory:

```bash
.venv/bin/python results/slew_limited_rate_20261128/evaluation/evaluate.py \
  --runs results/slew_limited_rate_20261128/campaign/runs \
  --registration results/slew_limited_rate_20261128/protocol/frozen_stage01/registration.json \
  --seal results/slew_limited_rate_20261128/campaign/outputs_sealed.json \
  --output results/slew_limited_rate_20261128/evaluation/NEW_REVIEW
```

The recorded launcher runs new physics and is unnecessary for saved-data review.
