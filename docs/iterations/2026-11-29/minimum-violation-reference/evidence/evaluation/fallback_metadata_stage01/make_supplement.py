"""Posthoc clarification of endpoint-only primary scale metadata; no new trial."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np

ROOT=Path(__file__).resolve().parents[4];HERE=Path(__file__).resolve().parent;BASE=HERE.parents[1]


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def main():
    primary=BASE/'evaluation/completed_stage01/report.json';rows=BASE/'campaign/straight_m100_M/feature_rows.jsonl'
    inputs=[primary,rows,BASE/'feature/limiter.py',BASE/'feature/settings.json',Path(__file__).resolve()]
    write(HERE/'registered_before_ledger_read.json',dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),posthoc=True,inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},purpose='Clarify endpoint-only scales metadata. Frozen primary/source unchanged; no new metrics, simulation, parameters or trial.'))
    prior=binding(primary);data=json.loads(primary.read_text());found=[]
    for line in rows.open():
        row=json.loads(line);f=row['feature']
        if f['feasible_scalar_exists']:continue
        cap=np.asarray(f['physical_input_bounds']);native=np.asarray(f['native_presync_command']);projected=np.asarray(f['projected_presync_command'])
        nativepeak=float(np.max(abs(native/cap)));bestpeak=float(np.max(abs(projected/cap)))
        assert abs(nativepeak-f['native_fallback_normalized_peak'])<1e-12 and abs(bestpeak-f['minimum_violation_normalized_peak'])<1e-12
        found.append(dict(time_s=row['time_s'],alpha=f['scale'],previous_alpha=f['previous_scale'],native_same_state_normalized_peak=nativepeak,minimax_same_state_normalized_peak=bestpeak,
            feasible_scalar_exists=f['feasible_scalar_exists'],projected_presync_feasible=f['projected_presync_feasible'],actual_projected_within_box_tolerance=f['actual_projected_within_box_tolerance'],
            minimum_violation_fallback=f['minimum_violation_fallback'],fallback_bypassed_recovery=f['fallback_bypassed_recovery'],fallback_recovery_rate_override=f['fallback_recovery_rate_override'],
            override_flags={k:v for k,v in f.items() if 'override' in k},optimization_is_not_feasibility_certificate=f['fallback_optimization_is_not_feasibility_certificate']))
    assert len(found)==data['arms']['M']['fallback_summary']['infeasible_rows']==6
    write(HERE/'report.json',dict(iteration='I-102',posthoc_metadata_supplement=True,primary_report_unchanged=prior,
        clarification='Primary fallback_summary.scales=[1,1] contains first/last overall trajectory rows only. It is neither the fallback-only alpha range nor a statement that fallback alpha is always1.',
        primary_endpoint_only_scales=data['arms']['M']['fallback_summary']['scales'],fallback_rows=found,
        actual_fallback_alpha_range=[min(r['alpha'] for r in found),max(r['alpha'] for r in found)],
        scope='Six same-M-state pre-sync comparisons before native preview/fade/clipping, dimensionless command/bound peaks. No paired physical counterfactual and no feasibility/stability certificate. Frozen acceptance metrics/decisions unchanged.'))
    assert binding(primary)==prior
    write(HERE/'artifact_manifest.json',{p.name:binding(p) for p in sorted(HERE.iterdir()) if p.is_file()})
    print(json.dumps(dict(rows=len(found),alpha_range=[min(r['alpha'] for r in found),max(r['alpha'] for r in found)],primary_unchanged=True)))


if __name__=='__main__':main()
