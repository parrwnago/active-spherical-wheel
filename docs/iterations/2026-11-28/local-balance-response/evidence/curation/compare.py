"""Compare closed primary and independent I90 scalar decisions; no new rules."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]

def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def main():
    out=BASE/'curation/comparison_stage01';out.mkdir(exist_ok=False)
    a=BASE/'evaluation/completed_stage01/report.json';b=BASE/'verification/completed_stage01/report.json'
    p=json.loads(a.read_text());v=json.loads(b.read_text())['metrics'];items=[];gates=[]
    for left,right in [('velocity','translation'),('world_angular_velocity','world_angular')]:
        x,y=p['primary'][left],v[right]
        for l,r in [('actual_increment','actual_increment'),('error','increment_error'),('nochange_error','constant_velocity_baseline_error')]:
            for metric in ('rms','maximum'):items.append((left+'.'+l+'.'+metric,x[l][metric],y[r][metric]))
        for l,r in [('rms_error_limit','rms_error_limit'),('max_error_limit','max_error_limit'),('nochange_improvement_error_limit','improvement_error_limit')]:items.append((left+'.'+l,x[l],y[r]))
        for l,r in [('informative_actual_increment','informative'),('increment_rms_error','rms_error'),('increment_max_error','max_error'),('rms_better_than_nochange','rms_improvement')]:gates.append((left+'.'+l,x['gates'][l],y['checks'][r]))
    for l,r in [('rms','rms'),('maximum','maximum')]:items.append(('up.'+l,p['primary']['up_direction_error_deg'][l],v['up_endpoint_deg'][r]))
    for l,r in [('up_direction_rms','rms'),('up_direction_max','maximum')]:gates.append((l,p['primary']['gates'][l],v['up_checks'][r]))
    for name,left,right in items:assert np.isclose(left,right,rtol=0,atol=1e-10),name
    for name,left,right in gates:assert left==right,name
    result=dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),inputs={str(x.relative_to(ROOT)):binding(x) for x in [a,b]},
        scalar_comparisons=[dict(name=n,primary=l,independent=r,absolute_error=abs(l-r)) for n,l,r in items],
        gate_comparisons=[dict(name=n,primary=l,independent=r) for n,l,r in gates],
        all_agree=True,maximum_scalar_error=max(abs(l-r) for n,l,r in items),scope='20 existing scalar metrics and10existingadequacydecisions, not newtests or newgates.')
    (out/'report.json').write_text(json.dumps(result,indent=2,sort_keys=True)+'\n')
    print(json.dumps(dict(scalars=len(items),gates=len(gates),max_error=result['maximum_scalar_error'],agrees=True)))

if __name__=='__main__':main()
