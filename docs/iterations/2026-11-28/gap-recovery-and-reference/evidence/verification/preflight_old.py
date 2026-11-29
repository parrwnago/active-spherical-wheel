"""Integration check of independent formulas against the closed old I91 report.

This reads only old, registered inputs. It does not import primary I95 metrics.
"""
from pathlib import Path
import importlib.util,json
import numpy as np

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i95_independent_preflight',HERE/'verify.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)


def main():
    out=HERE/'old_input_preflight_stage01';out.mkdir(exist_ok=False)
    p=v.I91/'campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz'
    report=v.I91/'evaluation/completed_stage01/report.json'
    v.save(out/'registered_before_arrays.json',dict(sources={str(x.relative_to(v.ROOT)):v.binding(x) for x in [Path(__file__),HERE/'verify.py']},inputs={str(x.relative_to(v.ROOT)):v.binding(x) for x in [p,report,v.ROUTE,v.I91DEFS]},scope='Existing I91 input/formula integration only; no new physics data.'))
    raw=v.load(p);spec=importlib.util.spec_from_file_location('i95_original_geometry',v.ROUTE);rmod=importlib.util.module_from_spec(spec);spec.loader.exec_module(rmod);r=rmod.make_route('straight')
    line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    feature=[dict(raw_native_reference_quat=q.tolist()) for q in raw['exact_reference_quat']]
    signals=v.series(raw,feature,line,raw)
    old=json.loads(report.read_text())
    # Locate the canonical case in the old report without depending on ordering.
    cases=old['cases'];baseline=cases['straight_m100_N'] if isinstance(cases,dict) else next(x for x in cases if x['case_id']=='straight_m100_N')
    summary=json.loads(p.with_name('summary.json').read_text())
    derived=v.strict_straight(raw,signals,summary,json.loads(v.I91DEFS.read_text()))
    existing={x['name']:x for x in baseline['performance_checks']};checks=[]
    for row in derived['performance_checks']:
        expected=existing[row['name']]
        assert row['passed']==expected['passed'],row['name']
        discrepancy=abs(float(row['actual'])-float(expected['actual']))
        assert discrepancy<1e-10,(row['name'],discrepancy)
        checks.append(dict(name=row['name'],passed=True,actual_discrepancy=discrepancy))
    v.save(out/'report.json',dict(existing_I91_only=True,strict_checks=checks,all_passed=True,not_new_physics_or_full_repo_tests=True))
    print(json.dumps(dict(all_passed=True,strict_decisions=len(checks),max_abs=max(x['actual_discrepancy'] for x in checks))))


if __name__=='__main__':main()
