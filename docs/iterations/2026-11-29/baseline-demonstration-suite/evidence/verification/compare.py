"""I113 closed primary/independent arithmetic comparison; never physics."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main(a):
 out=a.output.resolve();out.mkdir(exist_ok=False);inputs=[a.primary.resolve(),a.independent.resolve(),a.primary_series.resolve(),a.independent_series.resolve()];save(out/'registered_before_reports_arrays.json',dict(iteration='I-113',source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},absolute_tolerance=2e-9,relative_tolerance=1e-9,scope='Same declared physicalclock/polyline resolution, independent arithmetic; no new gates or physicalsimulation.'))
 p,v=[json.loads(path.read_text()) for path in inputs[:2]];assert p['iteration']==v['iteration']=='I-113';assert set(p['cases'])==set(v['cases']);rows=[]
 def compare(path,x,y):
  if isinstance(x,dict):
   assert isinstance(y,dict),path
   for k in x:compare(path+'.'+k,x[k],y[k])
  elif isinstance(x,list):
   assert len(x)==len(y),path
   for i,(xx,yy) in enumerate(zip(x,y)):compare(path+'.'+str(i),xx,yy)
  else:
   numeric=isinstance(x,(int,float)) and not isinstance(x,bool) and isinstance(y,(int,float)) and not isinstance(y,bool);error=abs(float(x)-float(y)) if numeric else None;ok=error<=2e-9+1e-9*abs(float(y)) if numeric else x==y;rows.append(dict(path=path,absolute_error=error,passed=bool(ok)))
 for key in ['case_count','full_nine_case_suite','all_selected_cases_pass','lead_I109_all50_exact']:compare(key,p[key],v[key])
 for case,row in p['cases'].items():
  for key in ['rows','end_s','complete_no_physical_failure','window_coverage','windows','performance_checks','performance_passed','final_window_censored','historical_world_z_final_passed']:compare(case+'.'+key,row[key],v['cases'][case][key])
 arrays=[]
 with np.load(inputs[2],allow_pickle=False) as ps,np.load(inputs[3],allow_pickle=False) as vs:
  common=set(ps.files)&set(vs.files)
  assert common
  for name in sorted(common):
   x,y=ps[name],vs[name];same=x.shape==y.shape and np.array_equal(np.isfinite(x),np.isfinite(y));finite=np.isfinite(x)&np.isfinite(y) if same else np.zeros(0,bool);error=float(np.max(abs(x[finite]-y[finite]))) if finite.any() else 0.;ok=bool(same and np.all(abs(x[finite]-y[finite])<=2e-9+1e-9*abs(y[finite])));arrays.append(dict(key=name,shape=list(x.shape),maximum_error=error,passed=ok))
 report=dict(iteration='I-113',all_agree=all(r['passed'] for r in rows+arrays),cases=list(p['cases']),full_nine_case_suite=p['full_nine_case_suite'],scalar_comparisons=len(rows),common_signal_arrays=len(arrays),maximum_scalar_discrepancy=max([r['absolute_error'] for r in rows if r['absolute_error'] is not None],default=0.),maximum_series_discrepancy=max([r['maximum_error'] for r in arrays],default=0.),independent_integrity_all_pass=v['all_selected_integrity_pass'],rows=rows,series=arrays)
 save(out/'report.json',report);save(out/'artifact_manifest.json',{path.name:bind(path) for path in out.iterdir() if path.is_file()});print(json.dumps({k:z for k,z in report.items() if k not in ['rows','series']}));assert report['all_agree'] and report['independent_integrity_all_pass']
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--primary-series',type=Path,required=True);p.add_argument('--independent-series',type=Path,required=True);p.add_argument('--output',type=Path,required=True);main(p.parse_args())
