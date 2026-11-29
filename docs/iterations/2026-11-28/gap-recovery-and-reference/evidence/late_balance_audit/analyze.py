"""Read-only I95 supplementary audit of the old late-eight lean loss.

No new controller policy or dynamics run. Magnitude and chronology are not
isolated causal contributions. All force vectors available here are aggregate.
"""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,csv
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/baseline_trajectory_suite_20261128';BANK=ROOT/'generated/offroad/flat/control_schedule.npz'
CASES=['eight_m100_N','eight_p030_N','eight_p090_N'];NAMES=['shell_A','shell_B','belt_A','belt_B']
TIMES=[102.,102.115,102.3,102.565,102.575,102.7,102.76,102.89,103.,103.105,103.21,103.22,103.3]
GROUPS=dict(position=slice(0,3),attitude=slice(3,6),joint_angle=slice(6,9),body_velocity=slice(9,12),body_angular_velocity=slice(12,15),joint_velocity=slice(15,18))


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
    if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    return x
def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False);f.write('\n')
def rot(q):
    q=np.asarray(q,float);q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)
def angles(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))


def main():
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
    paths={};sealpath=OLD/'campaign/outputs_sealed.json';seal=json.loads(sealpath.read_text())
    for case in CASES:
        folder=OLD/'campaign/runs'/case/'child/campaign/runs'/case;paths[case]=[folder/'precision.npz',folder/'rollout.npz']
        for p in paths[case]:assert binding(p)==seal['files'][str(p.relative_to(OLD))]
    save(out/'registered_before_arrays.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},inputs={str(p.relative_to(ROOT)):binding(p) for p in [BANK,sealpath,*[p for group in paths.values() for p in group]]},selection=dict(window_s=[102.,103.3],snapshots=TIMES,known_I92_shell_return_s={'eight_p030_N':102.575,'eight_p090_N':102.115}),scope='Supplementary old-data chronology/current-gain/error decomposition; no new policy, no outcome tuning or force-level causal claim.'))
    with np.load(BANK,allow_pickle=False) as z:b={k:z[k] for k in ['phase_rad','K','regime_code','side_code']}
    groups={}
    for regime in [0,1]:
        for side in [0,1]:
            mask=(b['regime_code']==regime)&(b['side_code']==side)&(abs(b['K'][:,0,4])<=100)
            groups[('belt_' if regime else 'shell_')+('B' if side else 'A')]=sorted(b['phase_rad'][mask])
    results={};flat=[]
    for case,(prec,roll) in paths.items():
        with np.load(prec,allow_pickle=False) as z:p={k:z[k] for k in z.files}
        with np.load(roll,allow_pickle=False) as z:r={k:z[k] for k in ['time_s','estimated_contact_points_m','contact_force_N','contact_moment_Nm']}
        t=p['time_s'];R=rot(p['exact_qpos'][:,3:7]);up=R[:,:,2];target=rot(p['exact_reference_quat'])[:,:,2]
        error_up=angles(up,target);target_rate=np.r_[0.,angles(target[1:],target[:-1])/.005]
        actual_rate=np.r_[0.,angles(up[1:],up[:-1])/.005]
        shaft=p['exact_qpos'][:,7];axis=np.einsum('nij,nj->ni',R,np.c_[np.cos(shaft),np.zeros(len(t)),-np.sin(shaft)])
        forkY=R[:,:,1];omega=np.einsum('nij,nj->ni',R,p['exact_qvel'][:,3:6]);carrier_omega=omega+p['exact_qvel'][:,6,None]*forkY
        shell_omega=carrier_omega[:,None,:]+p['exact_qvel'][:,7:9,None]*axis[:,None,:]
        snapshots=[]
        for at in TIMES:
            i=int(np.argmin(abs(t-at)));assert abs(t[i]-at)<1e-8
            K=p['exact_feedback_gain'][i];e=p['exact_error'][i];parts={name:-K[:,sl]@e[sl] for name,sl in GROUPS.items()}
            total=p['exact_estimated_support_loads_N'][i].sum();phase=p['exact_effective_phase_rad'][i];lookup={}
            matrices=[]
            for j,name in enumerate(NAMES):
                load=p['exact_estimated_support_loads_N'][i,j]
                if load<=0:continue
                x=np.asarray(groups[name]);near=min([phase,phase-2*np.pi,phase+2*np.pi],key=lambda v:max(x[0]-v,0.,v-x[-1]))
                lookup[name]=dict(load_N=load,phase_near_interval=near,minimum_phase=x[0],maximum_phase=x[-1],distance_outside_interval=max(x[0]-near,0.,near-x[-1]))
                point=r['estimated_contact_points_m'][i,j];lever=point-p['exact_qpos'][i,:3];J=np.zeros((2,5));J[:,0]=np.cross(forkY[i],lever)[:2]
                if j<2:J[:,j+1]=np.cross(axis[i],lever)[:2]
                else:J[:,j+1]=forkY[i,:2]
                matrices.append(J)
            M=np.vstack(matrices) if matrices else np.zeros((0,5));sv=np.linalg.svd(M*np.array([5.,5.,5.,.3,.3]),compute_uv=False);nonzero=sv[sv>1e-12]
            condition=float(nonzero[0]/nonzero[-1]) if len(nonzero)>1 else None
            command_parts={key:p[key][i] for key in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_fade_command_delta','exact_clipping_command_delta']}
            row=dict(time_s=t[i],up_error_deg=error_up[i],desired_up_rate_deg_s=target_rate[i],actual_up_rate_deg_s=actual_rate[i],body_up=up[i],reference_up=target[i],world_omega_rad_s=omega[i],carrier_omega_world_rad_s=carrier_omega[i],shell_omega_world_rad_s=shell_omega[i],joint_rates_rad_s=p['exact_qvel'][i,6:9],joint_reference_rad_s=p['exact_feedback_reference_qvel'][i,6:9],effective_phase_rad=phase,gain=K,error=e,lqr_parts=parts,command_parts=command_parts,applied_preceding=p['exact_previous_applied'][i],new_requested=p['exact_requested'][i],truth_loads_N=p['truth_patch_loads_N'][i],estimated_loads_N=p['exact_estimated_support_loads_N'][i],lookup=lookup,scaled_rolling_singular_values=sv,scaled_active_condition=condition,point_error_mm=1000*np.linalg.norm(p['exact_estimated_contact_point_m'][i]-p['truth_equivalent_point_m'][i]),net_ground_force_world_N=r['contact_force_N'][i],net_ground_moment_world_Nm=r['contact_moment_Nm'][i],gain_step_frobenius=float(np.linalg.norm(K-p['exact_feedback_gain'][i-1])),command_total_lqr_closure_max_abs=float(np.max(abs(sum(parts.values())-p['exact_lqr_command'][i]))))
            snapshots.append(row);flat.append(dict(case=case,time_s=t[i],up_error_deg=error_up[i],target_rate=target_rate[i],body_up_rate=actual_rate[i],omega_norm=np.linalg.norm(omega[i]),shaft_rate=p['exact_qvel'][i,6],shell_A_rate=p['exact_qvel'][i,7],shell_B_rate=p['exact_qvel'][i,8],phase=phase,condition=condition,gain_step=row['gain_step_frobenius'],shaft_command=p['exact_requested'][i,0],shell_A_command=p['exact_requested'][i,1],shell_B_command=p['exact_requested'][i,2]))
        m=(t>=102-1e-8)&(t<=103.3+1e-8);step=np.linalg.norm(np.diff(p['exact_feedback_gain'],axis=0).reshape(len(t)-1,-1),axis=1)
        results[case]=dict(snapshots=snapshots,maximum_gain_step=dict(time_s=float(t[1:][m[1:]][np.argmax(step[m[1:]])]),frobenius=float(step[m[1:]].max())),scope='Known kinematic axes/world rotations from q; rolling point Jacobian cross products, no dynamics. Gain parts are not causal force effects.')
    save(out/'report.json',dict(iteration='I-95',gain_intervals=groups,cases=results))
    with (out/'compact.csv').open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(clean({k:v['maximum_gain_step'] for k,v in results.items()})))


if __name__=='__main__':main()
