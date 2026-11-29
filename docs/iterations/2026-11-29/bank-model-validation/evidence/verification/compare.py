"""I112 report/series comparison of independent kinematics and primary algebra."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def write(p,x):
 with Path(p).open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main(a):
 out=a.output.resolve();out.mkdir(exist_ok=False);inputs=[a.primary.resolve(),a.independent.resolve(),a.primary_series.resolve(),a.independent_series.resolve()]
 write(out/'registered_before_reports_arrays.json',dict(iteration='I-112',source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Read-only independent-vs-primary arithmetic comparison; no new gates or physical predictions.',absolute_tolerance=2e-9,relative_tolerance=1e-9))
 primary,independent=[json.loads(p.read_text()) for p in inputs[:2]];rows=[]
 def compare(path,x,y):
  if isinstance(x,dict):
   assert isinstance(y,dict),path
   for k in x:
    if k not in y:raise AssertionError('Independent field missing '+path+'.'+k)
    compare(path+'.'+k,x[k],y[k])
  elif isinstance(x,list):
   assert len(x)==len(y),path
   for i,(xx,yy) in enumerate(zip(x,y)):compare(path+'.'+str(i),xx,yy)
  else:
   numeric=isinstance(x,(float,int)) and not isinstance(x,bool) and isinstance(y,(float,int)) and not isinstance(y,bool)
   error=abs(float(x)-float(y)) if numeric else None;passed=error<=2e-9+1e-9*abs(float(y)) if numeric else x==y
   rows.append(dict(path=path,absolute_error=error,passed=bool(passed)))
 assert primary['iteration']==independent['iteration']=='I-112'
 compare('overall_status',primary['overall_status'],independent['overall_status'])
 assert set(primary['conditions'])==set(independent['conditions'])
 selected=['rows','expected_rows','coverage_complete','root_velocity','COM_velocity','world_angular_velocity','up_direction_error_deg','constant_rate_up_direction_error_deg','root_position_error_m','COM_position_error_m','cross_position_error_m','constant_velocity_cross_position_error_m','lateral_Y','accuracy_gates','informativeness','status','interior']
 for name,row in primary['conditions'].items():
  for key in selected:compare(name+'.'+key,row[key],independent['conditions'][name][key])
 with np.load(inputs[2],allow_pickle=False) as p,np.load(inputs[3],allow_pickle=False) as q:
  common=sorted(set(p.files)&set(q.files));series=[]
  for key in common:
   x,y=p[key],q[key];same=x.shape==y.shape and np.array_equal(np.isfinite(x),np.isfinite(y));finite=np.isfinite(x)&np.isfinite(y) if same else np.zeros(0,bool)
   err=float(np.max(abs(x[finite]-y[finite]))) if finite.any() else 0.;ok=bool(same and np.all(abs(x[finite]-y[finite])<=2e-9+1e-9*abs(y[finite])))
   series.append(dict(key=key,shape=list(x.shape),max_abs=err,passed=ok))
  assert common,'No common independent signal arrays'
 report=dict(iteration='I-112',all_agree=all(r['passed'] for r in rows) and all(r['passed'] for r in series),scalar_comparisons=len(rows),common_series=len(series),maximum_scalar_discrepancy=max([r['absolute_error'] for r in rows if r['absolute_error'] is not None],default=0.),maximum_series_discrepancy=max([r['max_abs'] for r in series],default=0.),rows=rows,series=series)
 write(out/'report.json',report);write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps({k:v for k,v in report.items() if k not in ['rows','series']}));assert report['all_agree']
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--independent',type=Path,required=True);p.add_argument('--primary-series',type=Path,required=True);p.add_argument('--independent-series',type=Path,required=True);p.add_argument('--output',type=Path,required=True);main(p.parse_args())
