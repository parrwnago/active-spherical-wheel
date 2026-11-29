"""Report-only comparison; no scoring or redefinition of I102 metrics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json
HERE=Path(__file__).resolve().parent
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','raw_native_up_error_deg','saved_native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--primary',type=Path,required=True);ap.add_argument('--independent',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=False)
 reg=dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.resolve()):bind(p) for p in [a.primary,a.independent]},absolute_tolerance=2e-9,relative_tolerance=1e-9,scope='Post-recording report comparison only. Schema/summary inspected previously; before this comparison, no changed scores, gates or physics.')
 (a.output/'registered_before_comparison.json').write_text(json.dumps(reg,indent=2)+'\n');p=json.loads(a.primary.read_text());v=json.loads(a.independent.read_text());rows=[]
 def compare(name,x,y):
  if x is None or y is None:ok=x is None and y is None;err=None
  elif isinstance(x,bool) or isinstance(y,bool):ok=x==y;err=None
  elif isinstance(x,(int,float)) and isinstance(y,(int,float)):err=abs(x-y);ok=err<=2e-9+1e-9*max(abs(x),abs(y))
  else:ok=x==y;err=None
  rows.append(dict(name=name,primary=x,independent=y,passed=bool(ok),absolute_error=err))
 for arm in ['N','R','M']:
  x=p['arms'][arm];y=v['arms'][arm]
  for window,metrics in x['windows'].items():
   for key in KEYS:
    q=metrics[key];r=y['windows'][window][key]
    if q is None or r is None:compare(f'{arm}.{window}.{key}',q,r)
    else:
     for val in ['maximum','rms','peak_time_s']:compare(f'{arm}.{window}.{key}.{val}',q[val],r[val])
  for key in KEYS:compare(f'{arm}.end.{key}',x['end'][key],y['end'][key])
  for key in ['performance_passed','decision']:compare(f'{arm}.strict.{key}',x['I91_strict_full_route'][key],y['I91_strict_full_route'][key])
  other={z['name']:z for z in y['I91_strict_full_route']['performance_checks']}
  for row in x['I91_strict_full_route']['performance_checks']:
   for key in ['actual','limit','passed']:compare(f'{arm}.strict.{row["name"]}.{key}',row[key],other[row['name']][key])
  compare(f'{arm}.clipped_seconds',x['commands']['own']['clipped_any_seconds'],y['commands']['own']['clipped_any_seconds'])
  if arm!='N':
   compare(f'{arm}.infeasible_rows',x['fallback_summary']['infeasible_rows'],v['feature_audits'][arm]['infeasible_rows']);compare(f'{arm}.first_infeasible_s',x['fallback_summary']['first_infeasible_s'],v['feature_audits'][arm]['first_infeasible_s'])
 for key in ['first_N_to_M_s','first_R_to_M_s']:
  for field,val in p[key].items():compare(key+'.'+field,val,v[key][field])
 for arm in ['R','M']:
  xx=p['comparisons'][arm];yy=v['comparisons'][arm];other={x['name']:x for x in yy['checks']}
  for row in xx['checks']:
   for key in ['actual','limit','passed']:compare(arm+'.paired.'+row['name']+'.'+key,row[key],other[row['name']][key])
  compare(arm+'.paired.passed',xx['passed'],yy['passed'])
 for name in ['native_all79_parity','historical_R_all79_parity']:
  for row in p[name]:compare(name+'.'+row['field'],row['bit_exact'],v[name][row['field']])
 compare('decision',p['decision'],v['decision']);report=dict(iteration='I-102',all_agree=all(x['passed'] for x in rows),comparisons=len(rows),maximum_numeric_discrepancy=max([r['absolute_error'] for r in rows if r['absolute_error'] is not None],default=0.),rows=rows)
 (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');assert report['all_agree'],[x for x in rows if not x['passed']];print(json.dumps({k:x for k,x in report.items() if k!='rows'}))
if __name__=='__main__':main()
