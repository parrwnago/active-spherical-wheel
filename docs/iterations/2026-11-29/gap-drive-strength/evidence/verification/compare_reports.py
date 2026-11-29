"""Compare closed independent/primary I97 results, without new metric rules."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    save(a.output/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p):binding(p) for p in [a.primary,a.independent]},scope='Arithmetic agreement of closed reports, not new tests, trials or outcome rules.'))
    x,y=[json.loads(p.read_text()) for p in [a.primary,a.independent]];values=[];booleans=[]
    def compare(name,left,right):
        if isinstance(left,dict):
            for key,value in left.items():compare(name+'.'+key,value,right[key])
        elif isinstance(left,list):
            assert len(left)==len(right),(name,len(left),len(right))
            for i,(v,w) in enumerate(zip(left,right)):compare(name+f'[{i}]',v,w)
        elif isinstance(left,bool):assert left==right,name;booleans.append(name)
        elif isinstance(left,(int,float)):
            delta=abs(float(left)-float(right));assert delta<=1e-10,(name,left,right,delta)
            values.append(dict(name=name,primary=left,independent=right,absolute_error=delta))
        else:assert left==right,(name,left,right)
    for key in ['iteration','feature','decision','paired_initial_gate_passed','default_adoption']:compare(key,x[key],y[key])
    if x['decision']!='STOP_FEATURE_EARLY_PHYSICAL_STOP':
        for side in ['native','candidate']:
            for key in ['windows','end','commands','extra_ledger','low_motion_spans','longest_stall_s','low_motion_exposure_s','goal_and_settling_evaluated']:compare(side+'.'+key,x[side][key],y[side][key])
        for key,value in x['first_difference_s'].items():compare('first_difference_s.'+key,value,y['first_difference_s'][key])
        achecks={r['name']:r for r in x['checks']};bchecks={r['name']:r for r in y['checks']};assert set(achecks)==set(bchecks)
        for key,value in achecks.items():compare('gate.'+key,value,bchecks[key])
        gates=len(achecks)
    else:gates=0
    parity={r['field']:r['bit_exact'] for r in x['native_all79_parity']};other={r['field']:r['bit_exact'] for r in y['native_all79_parity']}
    assert len(parity)==79 and parity==other and all(parity.values())
    report=dict(iteration='I-97',decision_agrees=True,gate_decisions_agree=gates,scalar_comparisons=len(values),boolean_comparisons=len(booleans),native_all79_agrees=True,maximum_absolute_error=max([v['absolute_error'] for v in values],default=0.),rows=values,scope='Same closed physical recordings, independently reduced; no extra physical trial count.')
    save(a.output/'report.json',report);print(json.dumps({k:v for k,v in report.items() if k!='rows'}))


if __name__=='__main__':main()
