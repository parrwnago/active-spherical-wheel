# I110 control/normal audit — closed saved-data reconstruction

All three native I109 cases are analyzed at the fixed clocks0–32.5s and5–13s.
No new physics, controller, camera, observer update or contact solver is run.
Registration binds68source files and335inputs before own numeric reductions;
six focused synthetic frame/filter/ledger contracts pass before execution.
The common scope is posthoc: I109 outcomes were already known.

`completed_stage01/report.json` and `series.npz` are closed. All seven
reconstruction categories pass in each case. Controller-normal recurrence,
carried normal trace, inferred record loads, static holding formula and native
rolling references reproduce the original arrays with zero maximum component
error. LQR block sums, original command ledgers and orientation error also
close within the fixed tolerances. This is arithmetic/source consistency, not
proof that the control or equivalent-normal model is physically optimal.

The bank's descriptive0.5deg cross-angle thresholds occur at6.735s for
pressure-weighted physical facet normal,6.780s for observer-intrinsic normal,
6.795s for used normal/desired lean and6.835s for actual lean. Sustained
|vY|>=10mm/s starts6.790s, |Y|>=2mm at6.820s, using50ms dwell. These are
different-signal threshold times, not identified impact or causal delay.

At the previously known8.720s bank peak, Y=−28.913mm but vY=−.155mm/s,
desired cross lean+5.681deg, actual+5.880deg, body-to-target error.203deg.
Both belts and preview increments are zero, loaded support is shell A and
commands are unsaturated. Shell A holding+.175434N m is part of total
+.183828N m. Six LQR state-block contributions are retained separately.
Rolling shaft/shell rates have cancelling world-cross reference contributions;
no torque request is projected through a velocity Jacobian.

That peak does not exclude an earlier belt contribution. At the fixed7.000s
snapshot, inferred support is fully belt A(18.247N), and its new speed command
is+23.359mm/s while rolling feedforward is only−.0277mm/s and holding FF is
zero. The rest is LQR feedback. Its belt surface world-cross column+.999885
makes the belt-only equivalent root-translation contribution−23.356mm/s,
toward the observed downhill departure. At6.5s belt A already requests
+5.505mm/s. Thus the controller does command an early downhill-compatible
belt motion during bank entry. This may be part of generating the uphill body
lean; it is not automatically a sign error. Actual root motion also depends
on body rotation/joint motion and forces; a velocity contribution is not an
independent force or causal percentage. The later zero-belt peak cannot
exonerate this earlier loaded action.

At that state the loaded shell's LQR position block is−.07633N m, attitude
+ .09077, angular-velocity+.06520 and joint-rate−.06962. Opposing terms are
part of one balance/tracking command. The shell's velocity Jacobian says a
positive relative shell rate has a+Y shell-only, pure-translation-compatible
root contribution there; it does not say a positive motor torque immediately
moves the whole robot+Y. Motor reaction, body rotation and contact forces also
matter. A balancing response may first move the wheel away while changing
lean; these data do not prove that explanation uniquely or establish a sign bug.

Desired body-up is intentionally different from ground normal: its horizontal
lean is−lean_factor*normal_xy plus planned acceleration/gravity. Their mutual
angle is not a tracking error. Raw wrench-equivalent normal, observer-filtered
wrench normal, final20ms/200ms controller normal and physical pressure normal
are separate signals. On rims the whole normal slows to200ms; a resting
two-rim hold removes only axial innovation before renormalization. Bank focus
has.710s of rim filtering and no axial hold; full/focus clipping exposure is
zero. Even flat terrain has equivalent-normal/facet differences near rims.

Same-state raw-normal/facet alternatives affect normal-derived attitude,
shaft-position consistency, vertical-reference and holding contributions only.
Their presynchronization command differences are algebraic sensitivities with
recorded state/gain/loads frozen. Preview and subsequent motion are not replayed;
these are not oracle-controller or physical counterfactual results. The
kinematic authority values use native preference scales, not motor limits or
force authority. Root/whole-COM/relative-motion diagnosis belongs to the
separate physics audit.

The desired lean varies while native angular-rate references remain zero and
rolling references assume zero desired body angular rate. A coordinated
reference generator could be a future consistency hypothesis. I87/I88 already
tested rate-only treatments with regressions; neither those trials nor this
audit establishes a new coordinated fix. No controller change follows here.

Reproduction uses the original registered paths and a fresh output:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  build/tools/bin/micromamba run -p build/gazebo-env python \
  results/bank_entry_diagnosis_20261129/control_audit/audit.py \
  --output results/bank_entry_diagnosis_20261129/control_audit/reproduce_01
```

Do not overwrite closed registration/output stages. Stored row0 used normal is
the recurrence anchor and its reset-intrinsic discrepancy is separately
reported. Last-solve normal has no captured t0 value; missing pressure remains
unknown. File hashes and final unchanged-input check are in
`completed_stage01/closure.json`.
