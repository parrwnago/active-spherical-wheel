"""Supplemental exact last-solve pressure-direction and endpoint-mask comparison."""
from pathlib import Path
import hashlib,json
import numpy as np
BASE=Path(__file__).resolve().parents[1];HERE=Path(__file__).resolve().parent
out=HERE/'last_pressure_stage01';out.mkdir(exist_ok=False)
paths=[Path(__file__),HERE/'completed_stage01/series.npz',BASE/'control_audit/completed_stage01/series.npz']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
save(out/'registered_before_arrays.json',dict(files={str(p):bind(p) for p in paths},scope='Last-solve pressure angle comparison for allthree nativecases, pairedendpointrows1..6500; angleabstol3e-6degunchanged. Report closedfocus endpoint(5,13] andstateinclusive[5,13] separately. No new gate/physics.'))
r={}
with np.load(paths[1],allow_pickle=False) as a,np.load(paths[2],allow_pickle=False) as c:
 for case in ['flat_N','ramp_N','bank_N']:
  x=a[case+'__normal_estimated_to_pressure_last_deg'];y=c[case+'__used_vs_facet_deg'][1:];t=a[case+'__hold_end_s'];valid=np.isfinite(x)&np.isfinite(y);err=float(np.max(abs(x[valid]-y[valid])));rr=dict(max_abs_angle_difference_deg=err,finite_masks_same=bool(np.array_equal(np.isfinite(x),np.isfinite(y))),passed=bool(err<=3e-6),focus={})
  for name,mask in [('completed_hold',(t>5+1e-9)&(t<=13+1e-9)),('inclusive_control_state',(t>=5-1e-9)&(t<=13+1e-9))]:
   v=x[valid&mask];rr['focus'][name]=dict(rows=int(mask.sum()),valid_rows=len(v),rms_deg=float(np.sqrt(np.mean(v*v))))
  r[case]=rr
save(out/'report.json',r);save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(r,indent=2))
