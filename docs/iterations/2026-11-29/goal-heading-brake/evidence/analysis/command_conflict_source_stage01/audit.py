"""Posthoc same-state K free-shell rate-feedback versus goal-brake ledger."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,importlib.util
import numpy as np
ROOT=Path(__file__).resolve().parents[4];HERE=Path(__file__).resolve().parent;BASE=HERE.parents[1]
PRIOR=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py';s=importlib.util.spec_from_file_location('K_command_conflict_math',PRIOR);v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(v.clean(x),f,indent=2,allow_nan=False);f.write('\n')
def stat(x):return dict(minimum=float(np.min(x)),maximum=float(np.max(x)),mean=float(np.mean(x)),median=float(np.median(x))) if len(x) else None

def main():
 p=argparse.ArgumentParser();p.add_argument('--candidate',type=Path,required=True);a=p.parse_args();out=BASE/'analysis/command_conflict_stage01';out.mkdir(exist_ok=False)
 outer=a.candidate.resolve();paths=dict(precision=outer/'child/campaign/runs/eight_p090_N/precision.npz',features=outer/'feature_rows.jsonl',outcome=outer/'outcome.json',seal=outer.parent/'outputs_sealed.json')
 save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),prior_math=bind(PRIOR),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths.values()},window_s=[123.25,133],snapshots_s=[123.25,123.75,124,125,127,129,131,133],scope='Same-state native LQR column-block ledger versus declared goal helper and observed shell rates; covariance/opposition is not a paired causal effect. No simulation or policy/criteria changes.'))
 d=v.load(paths['precision']);t=d['time_s'];m=v.mask(t,123.25,133);ids=np.flatnonzero(m);features={};selected={int(np.argmin(abs(t-clock))) for clock in [123.25,123.75,124,125,127,129,131,133]}
 for i,line in enumerate(paths['features'].open()):
  if i in selected:features[i]=json.loads(line)['feature']
 K=d['exact_feedback_gain'];e=d['exact_error'];velocity=-np.einsum('nij,nj->ni',K[:,:,15:18],e[:,15:18]);own=-np.stack([K[:,j,15+j]*e[:,15+j] for j in range(3)],axis=1)
 np.testing.assert_allclose(d['exact_lqr_command'],-np.einsum('nij,nj->ni',K,e),atol=1e-11,rtol=0)
 native_pre=sum(d[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command']);post_sync=native_pre+d['exact_transition_command_delta'];helper=d['exact_heading_command'];post_heading=post_sync+helper
 np.testing.assert_allclose(post_heading+d['exact_fade_command_delta'],d['exact_requested'],atol=1e-11,rtol=0);np.testing.assert_allclose(d['exact_requested']+d['exact_clipping_command_delta'],d['exact_applied'],atol=1e-11,rtol=0)
 loads=d['exact_estimated_support_loads_N'];held=None;heldrows=[]
 for load in loads:
  if sum(load)>.001:held=load.copy()
  heldrows.append(np.zeros(4) if held is None else held.copy())
 heldrows=np.asarray(heldrows);free=heldrows[:,:2]<=.05*heldrows.sum(axis=1)[:,None];free &= heldrows.sum(axis=1)[:,None]>0
 snapshots=[]
 for i in sorted(selected):
  feature=features[i];goal=feature['goal_brake'];snapshots.append(dict(time_s=t[i],free_shells=free[i],inferred_loads_N=loads[i],truth_loads_N=d['truth_patch_loads_N'][i],goal_ramp=goal['ramp'],world_z_rate_rad_s=goal['world_z_rate_rad_s'],total_body_angular_speed_rad_s=float(np.linalg.norm(d['exact_qvel'][i,3:6])),joint_actual_rate_rad_s=d['exact_qvel'][i,6:9],joint_reference_rad_s=d['exact_feedback_reference_qvel'][i,6:9],joint_rate_error=e[i,15:18],native_LQR_joint_rate_block=velocity[i],native_LQR_own_joint_rate_term=own[i],native_LQR_all=d['exact_lqr_command'][i],native_LQR_other_terms=d['exact_lqr_command'][i]-velocity[i],support=d['exact_support_command'][i],rolling=d['exact_rolling_feedforward'][i],native_presync=native_pre[i],transition=d['exact_transition_command_delta'][i],post_sync=post_sync[i],helper=helper[i],post_heading=post_heading[i],fade=d['exact_fade_command_delta'][i],requested=d['exact_requested'][i],clipping=d['exact_clipping_command_delta'][i],applied=d['exact_applied'][i],bounds=d['exact_input_bounds'][i]))
 per_shell={}
 for j,name in [(1,'shell_A'),(2,'shell_B')]:
  good=m&free[:,j-1]&(abs(helper[:,j])>1e-6);h=helper[good,j];rate=velocity[good,j];native=d['exact_lqr_command'][good,j];n=len(h)
  per_shell[name]=dict(considered_rows=n,opposing_joint_rate_block_rows=int(np.sum(rate*h<0)),opposing_all_native_LQR_rows=int(np.sum(native*h<0)),native_rate_block_Nm=stat(rate),helper_Nm=stat(h),signed_rate_block_over_helper=stat(rate/h),same_state_rate_block_helper_correlation=None if n<2 or np.std(rate)==0 or np.std(h)==0 else float(np.corrcoef(rate,h)[0,1]),actual_speed_abs_peak_rad_s=float(np.max(abs(d['exact_qvel'][m,6+j]))),reference_speed_abs_peak_rad_s=float(np.max(abs(d['exact_feedback_reference_qvel'][m,6+j]))))
 report=dict(iteration='I-104 posthoc command-conflict audit',window_s=[123.25,133],per_shell=per_shell,snapshots=snapshots,qualification='Each native block and helper is evaluated on the same observed K state. Opposing signs/ratios/correlations do not measure independent causal cancellation, energy, or a hypothetical controller without that block. Native joint-rate tracking includes measured-rate damping as well as the chosen reference. Torque caps do not bound shell speed or momentum; no change proposed by this audit.')
 save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(v.clean({k:x for k,x in report.items() if k!='snapshots'})))
if __name__=='__main__':main()
