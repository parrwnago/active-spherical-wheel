"""Posthoc H goal geometry/authority audit; no dynamics or heading policy run."""
from pathlib import Path
from datetime import datetime,timezone
import importlib.util,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
PRIOR=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py';spec=importlib.util.spec_from_file_location('goal_heading_prior',PRIOR);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(v.clean(x),f,indent=2,allow_nan=False);f.write('\n')
def stats(x):return dict(minimum=float(np.min(x)),maximum=float(np.max(x)),median=float(np.median(x)))
def main():
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False);p=ROOT/'results/gap_coordinated_recovery_20261129/campaign/eight_p090_H/child/campaign/runs/eight_p090_N/precision.npz';core=ROOT/'src/spherical_wheel/offroad_control.py'
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),helper_source=bind(core),prior_independent_math=bind(PRIOR),inputs={str(p.relative_to(ROOT)):bind(p)},scope='Read-only inferred loaded-shell eligibility, direct reaction yaw capacity and rate comparison on sealed H. No controller or physics, no stability forecast. Fixed window123.25–133 withsnapshots123.25,124,125,127,129,131,133; P.2 D.06 motor.15 horizontal.05 lever.12, existing5%free condition.'))
    data=v.load(p);t=data['time_s'];R=v.rotations(data['exact_qpos'][:,3:7]);axis=np.einsum('nij,nj->ni',R,np.c_[np.cos(data['exact_qpos'][:,7]),np.zeros(len(t)),-np.sin(data['exact_qpos'][:,7])]);vertical=axis[:,2];horizontal=np.sqrt(np.maximum(1-vertical**2,0));loads=data['exact_estimated_support_loads_N'];held=None;heldrows=[]
    for load in loads:
        if sum(load)>.001:held=load.copy()
        heldrows.append(np.zeros(4) if held is None else held.copy())
    heldrows=np.array(heldrows);free=heldrows[:,:2]<=.05*np.sum(heldrows,axis=1)[:,None];eligible=free.any(axis=1)&(abs(vertical)>=.12)&(np.sum(heldrows,axis=1)>.001)
    limit=np.minimum(.15,.05/np.maximum(horizontal,1e-6));capacity=abs(vertical)*limit*eligible;omega=np.einsum('nij,nj->ni',R,data['exact_qvel'][:,3:6]);wanted=.06*abs(omega[:,2]);m=v.mask(t,123.25,133);ids=np.flatnonzero(m);snapshots=[]
    for clock in [123.25,124,125,127,129,131,133]:
        i=int(np.argmin(abs(t-clock)));snapshots.append(dict(time_s=t[i],inferred_loads_N=loads[i],held_loads_N=heldrows[i],free_shells=free[i],axis_vertical=vertical[i],eligible=eligible[i],maximum_direct_yaw_reaction_Nm=capacity[i],zero_error_damping_request_Nm=wanted[i],world_z_rate_rad_s=omega[i,2],total_angular_speed_rad_s=np.linalg.norm(data['exact_qvel'][i,3:6]),shaft_rate_rad_s=data['exact_qvel'][i,6],shell_rates_rad_s=data['exact_qvel'][i,7:9]))
    report=dict(iteration='I-104 proposed feasibility audit only',window_s=[123.25,133],rows=len(ids),eligible_rows=int(eligible[m].sum()),eligibility_fraction=float(np.mean(eligible[m])),vertical_abs=stats(abs(vertical[m])),direct_yaw_capacity_Nm=stats(capacity[m]),zero_error_damping_request_Nm=stats(wanted[m]),damping_request_exceeds_capacity_rows=int(np.sum(wanted[m]>capacity[m]+1e-12)),shell_speed_abs_peak_rad_s=np.max(abs(data['exact_qvel'][m,7:9]),axis=0),shaft_speed_abs_peak_rad_s=float(np.max(abs(data['exact_qvel'][m,6]))),snapshots=snapshots,qualification='Capacity is direct motor reaction aboutworldZ, not closed-loop controllability, net contact wrench, or stability. LatchheadingPtermunknown until candidate, no forecast. Native helper caps torque but not shell angular momentum/speed; unloaded-shell runup remainspossible. Existing final criterion is total body rotation, notworldZ alone.')
    save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(v.clean(report)))
if __name__=='__main__':main()
