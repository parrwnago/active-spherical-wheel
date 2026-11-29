"""Agreement QA of closed I99 independent performance and primary reports."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')


def main():
    p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    save(a.output/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p):binding(p) for p in [a.primary,a.independent]},scope='Compare independently computed prefix/performance metrics and strict vectors. Full recovery-schema metadata is outside independent coverage. No new physics or gate changes.'))
    x,y=[json.loads(p.read_text()) for p in [a.primary,a.independent]];scalars=[];booleans=[];vectors=0
    def compare(name,left,right):
        if isinstance(left,dict):
            for k,value in left.items():compare(name+'.'+k,value,right[k])
        elif isinstance(left,list):
            assert len(left)==len(right),(name,len(left),len(right))
            for i,(v,w) in enumerate(zip(left,right)):compare(name+f'[{i}]',v,w)
        elif isinstance(left,bool):assert left==right,name;booleans.append(name)
        elif isinstance(left,(int,float)):
            error=abs(left-right);assert error<=1e-10,(name,left,right,error)
            scalars.append(dict(name=name,primary=left,independent=right,absolute_error=error))
        else:assert left==right,(name,left,right)
    compare('iteration',x['iteration'],y['iteration']);compare('decision',x['decision'],y['decision'])
    for key in ['native_all79_parity','historical_G_all79_parity']:
        first={r['field']:r['bit_exact'] for r in x[key]};other={r['field']:r['bit_exact'] for r in y[key]};assert len(first)==79 and first==other and all(first.values())
    if x['decision']!='ADVERSE_EARLY_H_STOP':
        for arm in ['N','G','H']:
            for key in ['windows','commands','end','low_motion_spans','longest_stall_s','low_motion_exposure_s','goal_and_settling_evaluated','command_closure_max_abs']:compare('prefix.'+arm+'.'+key,x['prefix'][arm][key],y['prefix'][arm][key])
        for arm in ['G','H']:
            compare('comparisons.'+arm,x['comparisons'][arm],y['comparisons'][arm]);vectors+=2
        for key,value in x['first_N_to_H_s'].items():compare('first_N_to_H_s.'+key,value,y['first_difference_s']['N_to_H'][key])
    for pk,yk in [('full_route_used_target','full_route_used'),('full_route_raw_native_target','full_route_raw_current_native')]:
        for arm in ['N','H']:
            first,other=x[pk][arm],y[yk][arm]
            for key in ['rows','tracking','attitude','motion','performance_checks','performance_passed','decision']:compare(pk+'.'+arm+'.'+key,first[key],other[key])
            for key in ['final_window_complete','final_samples','position_speed_balance_passed','total_angular_rotation_passed','required_settling_passed']:compare(pk+'.'+arm+'.settling.'+key,first['settling'][key],other['settling'][key])
            for key,value in other['settling']['final2s'].items():compare(pk+'.'+arm+'.settling.final2s.'+key,first['settling']['final2s'][key],value)
            vectors+=1
    result=dict(iteration='I-99',decision_agrees=True,metric_scalars_compared=len(scalars),boolean_comparisons=len(booleans),gate_vectors_compared=vectors,native_and_historical_G_all79_agree=True,maximum_absolute_error=max([r['absolute_error'] for r in scalars],default=0.),rows=scalars,scope='Independent direct prefix metrics, full performance criteria and final holds. Not independent replication of full recovery-schema metadata or additional physical trials.')
    save(a.output/'report.json',result);print(json.dumps({k:v for k,v in result.items() if k!='rows'}))


if __name__=='__main__':main()
