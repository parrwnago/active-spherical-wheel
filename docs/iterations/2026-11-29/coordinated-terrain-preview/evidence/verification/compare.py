"""I111 compare independently computed original application metrics and target views."""
from pathlib import Path
import argparse,hashlib,json

def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main(a):
 a.output.mkdir(exist_ok=False);save(a.output/'registered_before_reports.json',dict(source=bind(Path(__file__)),inputs={str(p):bind(p) for p in [a.primary,a.independent]},absolute_tolerance=2e-9,relative_tolerance=1e-9,scope='Selected original application windows/checks and raw-current-native attitude view; primary pairedengineeringdecision consumes these independent metrics and independentreferenceintegrity. No newacceptancegate.'));p=json.loads(a.primary.read_text());v=json.loads(a.independent.read_text());rows=[]
 def compare(path,x,y):
  if isinstance(x,dict):
   assert set(x)==set(y),(path,set(x)^set(y))
   for key in x:compare(path+'.'+key,x[key],y[key])
  elif isinstance(x,list):
   assert len(x)==len(y),path
   for i,(a,b) in enumerate(zip(x,y)):compare(path+f'[{i}]',a,b)
  else:
   numeric=isinstance(x,(float,int)) and not isinstance(x,bool) and isinstance(y,(float,int)) and not isinstance(y,bool);err=abs(float(x)-float(y)) if numeric else None;ok=(err<=2e-9+1e-9*abs(float(y))) if numeric else x==y;rows.append(dict(path=path,absolute_error=err,passed=ok))
 for job in ['bank_N','bank_C','bank_P']:
  for key in ['rows','end_s','complete_no_physical_failure','windows','window_coverage','performance_checks','performance_passed','final_window_censored','historical_world_z_final_passed']:
   compare(job+'.'+key,p['cases'][job][key],v['cases'][job][key])
  for key in ['performance_checks','performance_passed','windows']:compare(job+'.raw_current_native_target_view.'+key,p['cases'][job]['raw_current_native_target_view'][key],v['cases'][job]['raw_current_native_target_view'][key])
  for group,keys in [('contact_assignment',['dominant_argmax_mismatch_held_s','support_presence_mismatch_held_s','dominant_evaluable_held_s','loadshare_TV_mean','equivalent_point_error_mm_rms']),('spatial',['wheelcentre_crossings','outside_path_corridor_15cm_held_s','outside_visual_bounds_held_s','outside_physical_mesh_bounds_held_s','actual_xy_bounds']),('contact_forces',['solves','windows','zero_normal_nonzero_tangent_rows'])]:
   for key in keys:compare(job+'.'+group+'.'+key,p['cases'][job][group][key],v['cases'][job][group][key])
 report=dict(iteration='I-111',comparisons=len(rows),all_agree=all(q['passed'] for q in rows),maximum_numeric_discrepancy=max([q['absolute_error'] for q in rows if q['absolute_error'] is not None],default=0.),independent_reference_integrity_all_pass=v['all_reference_policy_integrity_pass'],rows=rows);save(a.output/'report.json',report);save(a.output/'artifact_manifest.json',{q.name:bind(q) for q in a.output.iterdir() if q.is_file()});assert report['all_agree'],[q for q in rows if not q['passed']];print(json.dumps({k:q for k,q in report.items() if k!='rows'}))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--output',type=Path,required=True);main(p.parse_args())
