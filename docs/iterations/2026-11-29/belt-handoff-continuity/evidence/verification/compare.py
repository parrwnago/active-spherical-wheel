"""Compare independently computed I108 report fields without changing metrics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--primary',type=Path,required=True);ap.add_argument('--independent',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=False)
 registration=dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.resolve()):bind(p) for p in [a.primary,a.independent]},absolute_tolerance=2e-9,relative_tolerance=1e-9,scope='Report comparison only; metrics/definitions unchanged.')
 (out/'registered_before_reports.json').write_text(json.dumps(registration,indent=2)+'\n');p=json.loads(a.primary.read_text());v=json.loads(a.independent.read_text());rows=[]
 def compare(name,x,y):
  if x is None or y is None:ok=x is None and y is None;error=None
  elif isinstance(x,bool) or isinstance(y,bool):ok=x==y;error=None
  elif isinstance(x,(int,float)) and isinstance(y,(int,float)):
   error=abs(x-y);ok=error<=2e-9+1e-9*max(abs(x),abs(y))
  else:ok=x==y;error=None
  rows.append(dict(name=name,primary=x,independent=y,passed=bool(ok),absolute_error=error))
 for arm in ['N','S']:
  x=p['arms'][arm];y=v['arms'][arm];compare(arm+'.rows',x['rows'],y['rows'])
  for key in ['original_native_output_policy_unchanged','native_feedback_input_routing_verified','declared_output_policy_valid','original_native_only_evidence_valid','original_native_only_decision']:compare(arm+'.'+key,x[key],y[key])
  for window,metrics in x['windows'].items():
   for key in KEYS:
    q=metrics[key];r=y['windows'][window][key]
    if q is None or r is None:compare(f'{arm}.{window}.{key}',q,r)
    else:
     for value in ['maximum','rms','peak_time_s']:compare(f'{arm}.{window}.{key}.{value}',q[value],r[value])
  actual={r['name']:r for r in x['strict_I91']['performance_checks']};other={r['name']:r for r in y['strict_I91']['performance_checks']}
  for name,row in actual.items():
   compare(f'{arm}.strict.{name}.actual',row['actual'],other[name]['actual']);compare(f'{arm}.strict.{name}.passed',row['passed'],other[name]['passed'])
  compare(arm+'.strict.performance_passed',x['strict_I91']['performance_passed'],y['strict_I91']['performance_passed']);compare(arm+'.strict.decision',x['strict_I91']['decision'],y['strict_I91']['decision'])
  q=x['policy_ledger'];r=y['policy_ledger']
  for key in ['enabled_clock_held_B_step_max_m_s','active_held_rows','nonzero_applied_delta_rows','first_applied_delta_s','max_enabled_held_B_step_m_s','B_slew_bound_passed','fallback_rows','alpha_range']:
   if isinstance(q[key],list):
    for i,(aa,bb) in enumerate(zip(q[key],r[key])):compare(f'{arm}.policy.{key}.{i}',aa,bb)
   else:compare(f'{arm}.policy.{key}',q[key],r[key])
  for key in ['postnative_delta_peak_abs','actual_input_delta_peak_abs']:
   for i,(aa,bb) in enumerate(zip(q[key],r[key])):compare(f'{arm}.policy.{key}.{i}',aa,bb)
 for key,time in p['first_difference_s'].items():compare('first.'+key,time,v['first_difference_s'][key])
 report=dict(iteration='I-108',all_agree=all(r['passed'] for r in rows),comparisons=len(rows),maximum_numeric_discrepancy=max([r['absolute_error'] for r in rows if r['absolute_error'] is not None],default=0.),rows=rows)
 (out/'report.json').write_text(json.dumps(report,indent=2)+'\n');assert report['all_agree'],[r for r in rows if not r['passed']]
 print(json.dumps({k:x for k,x in report.items() if k!='rows'}))
if __name__=='__main__':main()
