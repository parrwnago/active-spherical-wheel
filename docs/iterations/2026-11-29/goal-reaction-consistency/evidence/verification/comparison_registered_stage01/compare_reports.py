"""Compare closed independently computed I105 performance and primary reports."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib

def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')
def main():
    p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    save(a.output/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p):binding(p) for p in [a.primary,a.independent]},scope='Closed direct full performance, six-window, preeffect history agreement; no new criteria, physics or full recovery-schema replication.'))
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
    for pk,yk in [('full_route_used_target','full_route_used'),('full_route_raw_native_target','full_route_raw_current_native')]:
        for arm in ['N','H','J','K','L']:
            first,other=x[pk][arm],y[yk][arm]
            for key in ['rows','tracking','attitude','motion','performance_checks','performance_passed']:compare(pk+'.'+arm+'.'+key,first[key],other[key])
            for key in ['final_window_complete','final_samples','position_speed_balance_passed','total_angular_rotation_passed','required_settling_passed']:compare(pk+'.'+arm+'.settling.'+key,first['settling'][key],other['settling'][key])
            for key,value in other['settling']['final2s'].items():compare(pk+'.'+arm+'.settling.final2s.'+key,first['settling']['final2s'][key],value)
            vectors+=1
    for arm,windows in x['windows'].items():
        for window,metrics in windows.items():
            for key,stats in metrics.items():
                for stat,value in stats.items():compare(f'windows.{arm}.{window}.{key}.{stat}',value,y['windows'][arm][window][key][stat])
    compare('K_prefix_parity.first_difference_s',x['K_prefix_parity']['first_difference_s'],y['K_L_first_difference_s'])
    for label,policy in y['declared_goal_reaction_policy_validity'].items():
        for key,value in policy.items():compare('declared_policy.'+label+'.'+key,x['declared_goal_reaction_policy_validity'][label][key],value)
    assert x['K_prefix_parity']['all79_before_first_changed_field_exact'] and y['all79_pre_effect_exact'] and y['physical_through_first_applied_exact']
    result=dict(iteration='I-105',all_agree=True,decision_agrees=True,metric_scalars_compared=len(scalars),boolean_comparisons=len(booleans),gate_vectors_compared=vectors,all79_prefix_and_physical_boundary_agree=True,maximum_absolute_error=max([r['absolute_error'] for r in scalars],default=0.),rows=scalars,scope='Direct unchanged12 performance/target views, final holds and fixedsixwindow metrics, declaredgoalvalidity separatefromnative-onlyfreeheadingpredicate. Private-reference/cache/ALLrowKe delta and Kpolicy newlyaudited for L; immutableindependentbaseline values N/H/J/K reused afterhash/window proofs, not recomputed or newcase counts. No same-state causal forceclaim. Recovery metadata outside independent coverage; no extra physical trial.')
    save(a.output/'report.json',result);print(json.dumps({k:v for k,v in result.items() if k!='rows'}))
if __name__=='__main__':main()
