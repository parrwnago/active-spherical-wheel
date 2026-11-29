"""Compare independently reduced I109 report subsets; no metric/gate changes."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json

def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--primary',type=Path,required=True);ap.add_argument('--independent',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=False);(a.output/'registered_before_reports.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p):bind(p) for p in [a.primary,a.independent]},absolute_tolerance=2e-9,relative_tolerance=1e-9,scope='Compareunchangednumeric/booleanfields only; independentmetricsandprimaryremainseparate.'),indent=2)+'\n');p=json.loads(a.primary.read_text());v=json.loads(a.independent.read_text());rows=[]
 def compare(path,x,y):
  if isinstance(x,dict):
   assert isinstance(y,dict)
   for k,xx in x.items():compare(path+'.'+k,xx,y[k])
  elif isinstance(x,list):
   assert isinstance(y,list) and len(x)==len(y)
   for i,(xx,yy) in enumerate(zip(x,y)):compare(path+f'.{i}',xx,yy)
  else:
   error=None
   if x is None or y is None:ok=x is None and y is None
   elif isinstance(x,bool) or isinstance(y,bool):ok=x==y
   elif isinstance(x,(int,float)) and isinstance(y,(int,float)):error=abs(x-y);ok=error<=2e-9+1e-9*max(abs(x),abs(y))
   else:ok=x==y
   rows.append(dict(name=path,passed=bool(ok),primary=x,independent=y,absolute_error=error))
 compare('initial',p['initial_physical_observer_prior_equal'],v['initial_physical_observer_prior_equal'])
 for name,x in p['cases'].items():
  y=v['cases'][name]
  for k in ['rows','end_s','complete_no_physical_failure','windows','window_coverage','performance_checks','performance_passed','decision','final_window_censored','historical_world_z_final_passed','original_native_output_policy_unchanged','native_feedback_input_routing_verified','declared_output_policy_valid']:compare(name+'.'+k,x[k],y[k])
  for k in ['enabled_clock_held_B_step_max_m_s','active_held_rows','nonzero_applied_delta_rows','first_applied_delta_s','max_enabled_held_B_step_m_s','B_slew_bound_passed','fallback_rows','alpha_range','postnative_delta_peak_abs','actual_input_delta_peak_abs']:compare(name+'.policy.'+k,x['policy_ledger'][k],y['policy_ledger'][k])
  for k in ['dominant_argmax_mismatch_held_s','support_presence_mismatch_held_s','dominant_evaluable_held_s','loadshare_TV_mean','equivalent_point_error_mm_rms']:compare(name+'.contact.'+k,x['contact_assignment'][k],y['contact_assignment'][k])
  for k in ['wheelcentre_crossings','outside_path_corridor_15cm_held_s','outside_visual_bounds_held_s','outside_physical_mesh_bounds_held_s','actual_xy_bounds']:compare(name+'.spatial.'+k,x['spatial'][k],y['spatial'][k])
  for k in ['solves','windows','zero_normal_nonzero_tangent_rows']:compare(name+'.forces.'+k,x['contact_forces'][k],y['contact_forces'][k])
 report=dict(iteration='I-109',comparisons=len(rows),all_agree=all(x['passed'] for x in rows),maximum_numeric_discrepancy=max([x['absolute_error'] for x in rows if x['absolute_error'] is not None],default=0.),rows=rows);(a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');assert report['all_agree'],[x for x in rows if not x['passed']];print(json.dumps({k:x for k,x in report.items() if k!='rows'}))
if __name__=='__main__':main()
