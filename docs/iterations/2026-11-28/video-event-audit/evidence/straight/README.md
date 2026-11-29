# I-92 straight-frame investigation

This is a completed **offline audit of existing I-91 Gazebo/DART recordings**.
No physics, observer update, controller command, threshold tuning, or new
closed-loop trial was run. The fixed native baseline, original gain bank and
`.60 m/s` operating belt cap are unchanged. The user supplied frames at physical
times20.80 and22.40 s; these are not10.4 and11.2 s despite2× playback.

The answer differs by phase and time. At20.80 s **all three robots have shell B
support, not belt support** in the saved positive-pressure diagnostics. At22.40 s
the−1 and+0.3 robots still have shell B support with both belts commanded zero.
Only+0.9 has loaded belt B then, and it is moving back toward the path at that
instant. A visible sideways displacement and a displayed belt-speed value
therefore do not, by themselves, show that loaded belt traction created the
departure.

## What the frames establish

The signed cross-track direction is perpendicular to the113° straight path.
Negative and positive are opposite sides of the same path; they are not robot
left/right, because platform heading changes. Cross-track error measures sideways
departure only. The video’s timed error includes error along the path as well.
For example, the+0.3 frame shows about126 mm timed error while its perpendicular
departure is120.8 mm.

| Physical time | Shaft start | Cross-track error | Cross-track velocity | Positive-pressure family | Preceding belt B input |
|---|---:|---:|---:|---|---:|
|20.80 s|−1.0 rad|−15.4 mm|−17.3 mm/s|shell B,18.058 N|+0.0284 m/s|
|20.80 s|+0.3 rad|−120.8 mm|+19.4 mm/s|shell B,18.086 N|0|
|20.80 s|+0.9 rad|+32.4 mm|+47.3 mm/s|shell B,18.137 N|+0.1446 m/s|
|22.40 s|−1.0 rad|−149.3 mm|−18.3 mm/s|shell B,18.176 N|0|
|22.40 s|+0.3 rad|−52.7 mm|+39.8 mm/s|shell B,18.128 N|0|
|22.40 s|+0.9 rad|+47.0 mm|−34.2 mm/s|belt B,18.190 N|+0.0741 m/s|

All six frame snapshots assign the same dominant family in the observer-derived
estimate and positive-pressure diagnostic. Estimated equivalent-point error is
0.026–0.137 mm at these frames. This does not imply every intervening contact
transfer was correct.

The20.80 s belt B inputs in−1 and+0.9 are transition/preparation commands; their
saved shell B pressure and zero belt pressure do not establish loaded belt
traction. At22.40 s, the+0.9 belt input is ordinary rolling feedforward0.06394 m/s
plus LQR0.01015 m/s from the22.395 s command. There is no preparation delta or clipping in that preceding
command. Its error has already peaked and is decreasing.

## The−1.0 rad event has an identified initiating contribution

The large later departure follows a configuration problem before the supplied
frame. Seven samples from20.430–20.585 s request a hinge reference exceeding
20 rad/s. At20.585 s the native rolling map’s scaled condition number is571.82,
and its raw common-shaft/shell-B references are+26.056/−91.896 rad/s. Shell B is
correctly selected and the equivalent point differs by0.140 mm from the saved
pressure aggregate.

The large joint-rate error directly creates a large LQR request. At20.585 s its
joint-velocity error block contributes+5.473 Nm on the shaft and−7.324 Nm on
shell B. The total shaft/shell-B requests are+4.741/−7.190 Nm, clipped to
+1.5/−0.6 Nm. Thus the command spike is predominantly feedback responding to an
unreasonable rolling reference at that instant; support feedforward contributes
only+0.0203/+0.00616 Nm on those axes. It is not a large loaded-belt request.

The current `.60` run and older `.30` I-77 run have exactly identical q, qvel,
requested commands, rolling references and pressure loads through20.995 s.
Emitted inputs first differ at20.685 s because of belt clipping; recorded state
first differs at21.000 s. The initiating singularity cluster is therefore the
same recorded event. The old I-77 causal intervention capped joint references
through the whole20.4–20.65 s cluster: its20.4–24 s peak departure fell from
148.934 to21.979 mm, whereas capping one isolated pulse did not help. This is
existing evidence that the cluster contributed to the old departure. It is not
a newly executed `.60` causal experiment or proof that every later motion has
one cause.

The present `.60` run peaks at151.014 mm departure at22.575 s; it is still moving
away at22.40 s and moving back by22.635 s. Intermittent shell/belt load-label
disagreements also occur during the intervening transfer. Their additional
physical contribution is not isolated by this audit.

## The+0.3 rad frame is already recovering from an earlier event

This robot has a separate poorly conditioned rolling-map sample at18.940 s:
condition822.12 and raw shaft/shell-B references+5.680/−18.306 rad/s. Shell B is
correctly selected, with0.069 mm equivalent-point error. Its shell-B request is
−1.283 Nm, clipped to−0.6 Nm; the joint-velocity LQR block alone requests−1.325 Nm
on that axis. Departure at that sample is only29.5 mm, with3.8 mm/s outward
cross speed.

The stronger outward motion occurs later amid intermittent shell/belt pressure
and inferred-family disagreements from roughly19.38–20.045 s. At19.730 s, cross
speed is−179.9 mm/s and total body angular speed62.1°/s. The saved pressure is
shell B21.859 N and belt B zero, despite preceding belt B+0.4370 m/s. Cross
departure peaks124.601 mm at20.560 s. By the supplied20.80 s frame it is already
returning, and it continues returning at22.40 s.

This chronology identifies an earlier reference spike and a subsequent dynamic
transfer/oscillation. **No controlled experiment here establishes their separate
contributions in this phase.** It would be wrong to assign all126 mm timed error
to the20.80 s displayed belt command or to declare singularity the sole cause.

Current `.60` and old `.30` q/qvel/pressure histories are bit identical throughout
all45 s. Their emitted commands differ at43 rows, beginning19.395 s. Six changed
emitted-command rows coincide with positive belt pressure in that same
precommand snapshot, so we do not label every changed command “unloaded.” The
next command acts after that state, and instantaneous last-solve pressure is not
a full interval traction measurement. The exact result is that changing this
belt clipping produced no difference in the recorded state trajectory.

## The+0.9 rad event is different

Its rolling-map condition stays below4.08 over the audited16–25 s window and
its maximum raw hinge reference is2.114 rad/s. This is not evidence of the same
large-reference singularity mechanism.

At20.200 s cross error is−9.0 mm and outward cross velocity+26.0 mm/s. By20.470 s
it has crossed the path: cross error+6.1 mm, cross velocity+129.7 mm/s, and total
body angular speed58.7°/s. Shell B is correctly assigned, the pressure-equivalent
point error is0.184 mm, and both belt inputs are zero. Actual shell-B angular
speed is7.619 rad/s versus reference1.688 rad/s. The total command is unsaturated
and dominated by support shaft torque0.244 Nm; the large measured shell motion
is not accompanied by a large forward shell-B request at that sample.

This establishes excess shell/body motion and lateral rolling before loaded
belt support first appears at20.855 s in this window. It does not establish
whether terrain forcing, earlier commands, reference posture, or their coupling
caused all of that motion. Departure continues to59.718 mm at21.830 s, when belt
B is loaded. At22.40 s the loaded-belt motion is part of a return toward the
path, not the beginning of another outward excursion.

## Evidence and reproduction

- [Fixed-window report](report.json), including exact preceding component ledgers,
  LQR error-block decomposition, known-model rolling maps and old/current exact
  array prefixes.
- [Timeline plot](straight_event_timeline.png) and [reduced plot arrays](plot_arrays.npz).
- [Post-hoc chronology report](supplement_report.json), selected after inspecting
  the fixed-window extrema and explicitly labelled as such.
- [Registration before reduction](registered_before_reduction.json) and
  [supplement registration](supplement_registered_before_reduction.json).
- [Audit source](audit.py) and [supplement source](supplement.py).

The registration verifies the three current precision/rollout/provenance/summary
files against the I-91 closed4894-file seal before reducing arrays. All86 common
provenance source origins, controller parameters and gain-bank numeric hashes
match the old native case for each phase. The operating belt cap is the stated
external I-91 intervention. Stateless observer/geometry reconstruction reproduces
every audited inferred load and equivalent point exactly. Independent command
ledger closure errors are at most3.4e−16, and all preceding inputs equal the
prior row’s emitted input. Physics-step, collision and contact-force APIs are
guarded; there were zero forbidden calls.

Commands originally used (exclusive output files require a fresh scratch copy of
the scripts for a later rerun):

```bash
.venv/bin/python results/video_event_audit_20261128/straight/audit.py --register
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 build/tools/bin/micromamba run -p build/gazebo-env python results/video_event_audit_20261128/straight/audit.py --run
.venv/bin/python results/video_event_audit_20261128/straight/supplement.py --register
.venv/bin/python results/video_event_audit_20261128/straight/supplement.py --run
```

These are all simulator diagnostics. Positive-pressure family aggregates describe
the last contact solve, not every contact force over a5 ms interval. They do not
by themselves identify complete lateral traction or prove force causality.
