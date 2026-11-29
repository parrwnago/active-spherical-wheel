"""Pre-I101 saved-data scope/equivalence check; no new controller/physics."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib
import numpy as np
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
PARENT=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/straight_m100_R'
PREC=PARENT/'child/campaign/runs/straight_m100_N/precision.npz';FEATURE=PARENT/'feature_rows.jsonl'
SOURCES=[Path(__file__),ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'src/spherical_wheel/sim.py',ROOT/'src/spherical_wheel/reference_effort.py',ROOT/'results/gap_recovery_and_reference_20261128/reference/adapter.py']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def main():
 out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
 save(out/'registered_before_arrays.json',dict(iteration='I-101 proposed scope check, not physical trial',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):bind(p) for p in SOURCES},inputs={str(p.relative_to(ROOT)):bind(p) for p in [PREC,FEATURE]},windows_s=[0.,45.],purpose='Count actual moving-unloaded held-vref usage and compare same-state oldR mutated-reference command with proposed command-only affine attenuation. Native nominaljointangle error is overwritten in configured rolling-shaft/free-shell feedback. No dynamics, new implementation or improvement claim.'))
 with np.load(PREC,allow_pickle=False) as z:p={k:z[k].copy() for k in z.files}
 t=p['time_s'];moving=np.linalg.norm(p['exact_reference_velocity_m_s'],axis=1)>0;unloaded=p['exact_estimated_support_loads_N'].sum(axis=1)<=.001;ids=np.flatnonzero(moving&unloaded)
 actual=p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+p['exact_lqr_command'];worst=0.;at=None;equal=0;count=0;changed=0
 with FEATURE.open() as f:
  for i,line in enumerate(f):
   d=json.loads(line)['feature'];r=np.asarray(d['native_joint_reference_rad_s']);B=np.asarray(d['gain_reference_columns']);native=np.asarray(d['native_presync_command']);alpha=d['scale'];candidate=native+(alpha-1)*(B@r)
   difference=float(np.max(abs(candidate-actual[i])));equal+=int(candidate.tobytes()==actual[i].tobytes());count+=1;changed+=int(alpha!=1.)
   if difference>worst:worst=difference;at=float(t[i])
 result=dict(scope='OldI95Rstraight−1 saved states only; no I101 physical trial or adoption.',rows=count,moving_unloaded_hold_reference_rows=len(ids),moving_unloaded_times_s=t[ids].tolist(),all_unloaded_rows=int(unloaded.sum()),reference_scale_changed_rows=changed,same_state_command_only_vs_existing_R_max_abs=worst,maximum_time_s=at,byte_identical_same_state_rows=equal,shaft_rolling_error_rule_max_abs=float(np.max(abs(p['exact_error'][:,6]-(p['exact_error'][:,0]/.12-p['exact_error'][:,4])))),shell_angle_error_max_abs=float(np.max(abs(p['exact_error'][:,7:9]))),source_argument='nominal_joints only feed qref joint positions; all three position errors overwritten in this configured mode. Changed _vref nominalintegration cannot affect live feedback/rolling/preview. Held-vref can differ only on moving-unloaded rows counted above.',roundoff_qualification='Different floating evaluation order may break bit parity and later nonlinear trajectories, but does not create a different feedback law. No claim that resulting numerical trajectory differences prove an improved method.')
 save(out/'report.json',result);save(out/'artifact_manifest.json',dict(files={q.name:bind(q) for q in out.iterdir() if q.is_file()}));print(json.dumps(result))
if __name__=='__main__':main()
