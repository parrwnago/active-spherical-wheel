"""Close an offline, saved-data audit of the I-91 late-eight observation."""
import csv,json,hashlib
from pathlib import Path
from datetime import datetime,timezone
import numpy as np
from analyze import binding,R,angle,clean
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
OLD=ROOT/'results/baseline_trajectory_suite_20261128'
OUT=HERE/'completed_stage02'
OUT.mkdir(exist_ok=False)
source=Path(__file__)
inputs={str(p.relative_to(ROOT)):binding(p) for p in [HERE/'analyze.py',HERE/'completed_stage01/report.json',OLD/'campaign/outputs_sealed.json']}
paths={}
for case in ['eight_p030_N','eight_p090_N']:
 p=OLD/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz';paths[case]=p;inputs[str(p.relative_to(ROOT))]=binding(p)
(OUT/'registered_before_arrays.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source={str(source.relative_to(ROOT)):binding(source)},inputs=inputs,selection='Descriptive anchors after return from early belt episode: +0.3 at 102.575 s, +0.9 at 102.115 s. First 2-degree body-up error, first 0.05 m/s cross-path velocity and first physical belt pressure above 0.1 N. No causal or acceptance threshold.'),indent=2)+'\n')
rows=[];results={}
for case,p in paths.items():
 with np.load(p,allow_pickle=False) as z:d={k:z[k] for k in z.files}
 t=d['time_s'];start=102.575 if case=='eight_p030_N' else 102.115
 rot=R(d['exact_qpos'][:,3:7]);ref=R(d['exact_reference_quat'])[:,:,2];err=angle(rot[:,:,2],ref)
 v=d['exact_reference_velocity_m_s'];tan=v/np.maximum(np.linalg.norm(v,axis=1),1e-30)[:,None];nor=np.c_[-tan[:,1],tan[:,0]]
 vl=np.einsum('ni,ni->n',d['exact_qvel'][:,:2],nor);truth=d['truth_patch_loads_N'];est=d['exact_estimated_support_loads_N'];mask=(t>=start-1e-8)&(t<=104.5+1e-8)
 anchors={}
 for name,m in [('return_to_shell',mask),('first_up_error_over_2deg',mask&(err>2)),('first_abs_lateral_velocity_over_0p05',mask&(abs(vl)>.05)),('first_physical_belt_load_after_return',mask&(truth[:,2:].sum(axis=1)>.1)),('first_inferred_belt_after_return',mask&(est[:,2:].sum(axis=1)>.1))]:
  j=np.flatnonzero(m)[0];k=j-1;anchors[name]=float(t[j]);
  rows.append(dict(case=case,event=name,time_s=round(float(t[j]),6),body_up_error_deg=float(err[j]),lateral_velocity_m_s=float(vl[j]),true_shell_A_N=float(truth[j,0]),true_shell_B_N=float(truth[j,1]),true_belt_A_N=float(truth[j,2]),true_belt_B_N=float(truth[j,3]),preceding_belt_A_m_s=float(d['exact_previous_applied'][j,3]),preceding_belt_B_m_s=float(d['exact_previous_applied'][j,4]),reference_up_change_since_return_deg=float(angle(ref[j],ref[np.argmin(abs(t-start))]))))
 results[case]=anchors
(OUT/'anchors.json').write_text(json.dumps(clean(results),indent=2)+'\n')
with (OUT/'anchors.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps(results))
