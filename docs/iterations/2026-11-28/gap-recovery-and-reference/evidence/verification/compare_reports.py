"""Agreement QA of independently derived I95 paired reports, no new gates."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    out=a.output;out.mkdir(parents=True,exist_ok=False)
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__)):binding(Path(__file__))},inputs={str(x):binding(x) for x in [a.primary,a.independent]},scope='Agreement after independent reductions; no change to outcome definitions or physical policy.'))
    x,y=[json.loads(path.read_text()) for path in [a.primary,a.independent]];rows=[]
    def compare(name,v,w):
        discrepancy=abs(float(v)-float(w));assert discrepancy<=1e-10,(name,v,w)
        rows.append(dict(name=name,primary=v,independent=w,absolute_error=discrepancy))
    assert x['feature']==y['feature'] and x['decision']==y['decision'] and x['paired_initial_gate_passed']==y['paired_initial_gate_passed']
    for side in ['native','candidate']:
        left,right=x[side],y[side]
        for window,group in left['windows'].items():
            for key,value in group.items():
                for stat,v in value.items():compare(side+'.'+window+'.'+key+'.'+stat,v,right['windows'][window][key][stat])
        for key,v in left['end'].items():compare(side+'.end.'+key,v,right['end'][key])
        compare(side+'.clipping',left['commands']['own']['clipped_any_seconds'],right['commands']['own']['clipped_any_seconds'])
        if x['feature']=='gap':
            for key in ['longest_stall_s','low_motion_exposure_s']:compare(side+'.'+key,left[key],right[key])
        else:
            old={r['name']:r for r in left['I91_strict_full_route']['performance_checks']}
            new={r['name']:r for r in right['I91_strict_full_route']['performance_checks']}
            for name,row in old.items():
                assert row['passed']==new[name]['passed'];compare(side+'.strict.'+name,row['actual'],new[name]['actual'])
    left={r['name']:r for r in x['checks']};right={r['name']:r for r in y['checks']}
    assert set(left)==set(right)
    for name,row in left.items():
        other=right[name];assert row['passed']==other['passed']
        if isinstance(row['actual'],(int,float)):
            compare('gate.'+name+'.actual',row['actual'],other['actual']);compare('gate.'+name+'.limit',row['limit'],other['limit'])
        else:assert row['actual']==other['actual'] and row['limit']==other['limit']
    report=dict(iteration='I-95',feature=x['feature'],decision_agrees=True,gate_decisions_agree=len(left),scalar_comparisons=len(rows),maximum_absolute_error=max(r['absolute_error'] for r in rows),rows=rows,scope='Arithmetic agreement only, not extra physical trials or full-repository tests.')
    save(out/'report.json',report);print(json.dumps({k:v for k,v in report.items() if k!='rows'}))


if __name__=='__main__':main()
