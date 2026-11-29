"""I92 observed late-eight event audit. No new dynamics or controller calls."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/baseline_trajectory_suite_20261128'
CASES=['eight_m100_N','eight_p030_N','eight_p090_N']
FAMILIES=['shell_A','shell_B','belt_A','belt_B']
COMMANDS=['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta']
SNAPSHOTS=[100.,101.,102.,102.5,103.,103.2,103.4,103.5,103.6,103.7,103.8,103.9,104.,104.2,104.5,105.,106.]


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda:f.read(1048576),b''):h.update(x)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v


def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def R(q):
    q=np.asarray(q,float);q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
        [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
        [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)


def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.einsum('...i,...i->...',a,b)))

def idx(t,x):
    j=int(np.argmin(abs(t-x)));assert abs(t[j]-x)<1e-8;return j


def first(t,mask):return float(t[np.flatnonzero(mask)[0]]) if np.any(mask) else None


def runs(t,labels,mask):
    ids=np.flatnonzero(mask);out=[];start=0
    for j in range(1,len(ids)+1):
        if j==len(ids) or labels[ids[j]]!=labels[ids[start]]:
            out.append(dict(start_s=float(t[ids[start]]),end_s=float(t[ids[j-1]]),label=labels[ids[start]]));start=j
    return out


def main():
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
    sealpath=OLD/'campaign/outputs_sealed.json';seal=json.loads(sealpath.read_text());paths={};inputs={str(sealpath.relative_to(ROOT)):binding(sealpath)}
    for case in CASES:
        inner=OLD/'campaign/runs'/case/'child/campaign/runs'/case
        paths[case]={name:inner/name for name in ['precision.npz','rollout.npz']}
        for p in paths[case].values():assert binding(p)==seal['files'][str(p.relative_to(OLD))];inputs[str(p.relative_to(ROOT))]=binding(p)
    save(out/'registered_before_arrays.json',dict(iteration='I-92',utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},inputs=inputs,selection='User frame103.90s in all3eight cases; fixed100–106s window. Descriptive crossing thresholds not causal/adoption gates.',thresholds=dict(loaded_pressure_N=.1,active_belt_m_s=.02,lateral_velocity_m_s=.05,pathnormal_error_m=.05,timed_error_m=.05),scope='Offline saved-data exploratory chronology; no new physics, forces perpatch unavailable, no causal counterfactual.'))
    cases={};series={}
    for case in CASES:
        with np.load(paths[case]['precision.npz'],allow_pickle=False) as z:p={k:z[k].copy() for k in z.files}
        with np.load(paths[case]['rollout.npz'],allow_pickle=False) as z:roll={k:z[k].copy() for k in ['time_s','contact_force_N','contact_moment_Nm','slip_speed_m_s','normal_force_N']}
        assert np.array_equal(roll['time_s'],p['time_s'].astype(roll['time_s'].dtype))
        t=p['time_s'];mask=(t>=100-1e-8)&(t<=106+1e-8);ids=np.flatnonzero(mask)
        rot,rr=R(p['exact_qpos'][:,3:7]),R(p['exact_reference_quat']);up,refup=rot[:,:,2],rr[:,:,2]
        velocity=p['exact_reference_velocity_m_s'];norm=np.linalg.norm(velocity,axis=1);tangent=velocity/np.maximum(norm,1e-30)[:,None];normal2=np.c_[-tangent[:,1],tangent[:,0]]
        vlat=np.einsum('ni,ni->n',p['exact_qvel'][:,:2],normal2);along=np.einsum('ni,ni->n',p['exact_qvel'][:,:2],tangent)
        poserr=p['exact_qpos'][:,:2]-p['exact_reference_xy'];cross=np.einsum('ni,ni->n',poserr,normal2);timed=np.linalg.norm(poserr,axis=1)
        rate=np.r_[np.nan,angle(refup[1:],refup[:-1])/.005];normalrate=np.r_[np.nan,angle(p['exact_estimated_normal'][1:],p['exact_estimated_normal'][:-1])/.005]
        truth=p['truth_patch_loads_N'];est=p['exact_estimated_support_loads_N'];total=truth.sum(axis=1);dom=np.array([FAMILIES[int(np.argmax(x))] if x.sum()>.1 else 'none' for x in truth]);edom=np.array([FAMILIES[int(np.argmax(x))] if x.sum()>.1 else 'none' for x in est])
        # Carrier shaft is bodyY; its localY/beltaxis equals fork localY. Tangentprojection uses current inferred normal, not unknown perpatchforce.
        axis=rot[:,:,1];n=p['exact_estimated_normal'];axis_tangent=axis-n*np.sum(n*axis,axis=1)[:,None]
        implied=-p['exact_previous_applied'][:,3:,None]*axis_tangent[:,None,:]
        vxy=p['exact_qvel'][:,:2];speed=np.linalg.norm(vxy,axis=1)
        cosine=np.sum(implied[:,:,:2]*vxy[:,None,:],axis=2)/np.maximum(np.linalg.norm(implied[:,:,:2],axis=2)*speed[:,None],1e-30)
        snap=[]
        for target in SNAPSHOTS:
            j=idx(t,target);k=j-1
            snap.append(dict(time_s=float(t[j]),position_xy=p['exact_qpos'][j,:2],velocity_xy=vxy[j],reference_velocity=velocity[j],path_tangent=tangent[j],pathnormal_velocity_m_s=float(vlat[j]),along_velocity_m_s=float(along[j]),pathnormal_error_m=float(cross[j]),timed_error_m=float(timed[j]),
                actual_support=dom[j],inferred_support=edom[j],truth_loads_N=truth[j],estimated_loads_N=est[j],physical_contact_points=p['truth_patch_points_m'][j],estimated_point=p['exact_estimated_contact_point_m'][j],
                preceding_held_command_start_s=float(t[k]),preceding_held_command=p['exact_previous_applied'][j],preceding_requested=p['exact_requested'][k],new_command_after_state=p['exact_applied'][j],new_requested_after_state=p['exact_requested'][j],
                preceding_command_components={key:p[key][k] for key in COMMANDS},new_command_components={key:p[key][j] for key in COMMANDS},
                belt_implied_body_tangent_velocity_world_m_s=implied[j],belt_implied_to_actual_xy_cosine=cosine[j],body_up_error_deg=float(angle(up[j],refup[j])),desired_up_world=refup[j],desired_up_rate_deg_s=float(rate[j]),estimated_normal_rate_deg_s=float(normalrate[j]),
                omega_world_deg_s=np.degrees(rot[j]@p['exact_qvel'][j,3:6]),ground_force_world_N=roll['contact_force_N'][j],ground_moment_world_Nm=roll['contact_moment_Nm'][j],slip_speed_m_s=float(roll['slip_speed_m_s'][j])))
        firsts=dict(first_true_belt_pressure_over_0p1N=first(t,mask&(truth[:,2:].sum(axis=1)>.1)),first_true_belt_majority=first(t,mask&(truth[:,2:].sum(axis=1)>.5*total)&(total>.1)),first_preceding_belt_abs_speed_over_0p02_and_true_beltload=first(t,mask&(np.max(abs(p['exact_previous_applied'][:,3:]),axis=1)>.02)&(truth[:,2:].sum(axis=1)>.1)),first_abs_pathnormal_velocity_over_0p05=first(t,mask&(abs(vlat)>.05)),first_abs_pathnormal_error_over_50mm=first(t,mask&(abs(cross)>.05)),first_timed_error_over_50mm=first(t,mask&(timed>.05)))
        peak=lambda x:dict(time_s=float(t[ids[np.nanargmax(abs(x[ids]))]]),value=float(x[ids[np.nanargmax(abs(x[ids]))]]))
        cases[case]=dict(snapshot_rows=snap,descriptive_first_crossings=firsts,actual_support_runs=runs(t,dom,mask),inferred_support_runs=runs(t,edom,mask),peaks=dict(pathnormal_velocity=peak(vlat),pathnormal_error=peak(cross),timed_error=peak(timed),desired_up_rate=peak(rate)),limitations='Truth load is last-solve pressure at state row, not complete heldinterval load/force. Groundforce is aggregate signed lastsolve only. Tangent projection uses inferred normal. Direction consistency is kinematic, not force/causal partition.')
        series[case]=dict(time_s=t[ids],pathnormal_velocity=vlat[ids],pathnormal_error=cross[ids],timed_error=timed[ids],truth_loads=truth[ids],estimated_loads=est[ids],previous_belt=p['exact_previous_applied'][ids,3:],new_belt=p['exact_applied'][ids,3:],desired_up_rate=rate[ids],native_up_error=angle(up[ids],refup[ids]),angular_world=np.degrees(np.einsum('nij,nj->ni',rot[ids],p['exact_qvel'][ids,3:6])),ground_force=roll['contact_force_N'][ids])
    save(out/'report.json',dict(iteration='I-92',cases=cases,physical_force_scope='Only aggregate force/moment and pressurebyfamily exist in these savedlogs; no1msforceledger for current+.3/+.9cases. No causal intervention performed.'))
    np.savez_compressed(out/'signals.npz',**{case+'__'+key:value for case,s in series.items() for key,value in s.items()})
    fig,axes=plt.subplots(5,3,figsize=(17,14),sharex=True)
    for col,(case,s) in enumerate(series.items()):
        t=s['time_s'];axes[0,col].set_title(case)
        axes[0,col].plot(t,1000*s['timed_error'],label='timed error');axes[0,col].plot(t,1000*s['pathnormal_error'],label='signed cross-track')
        axes[1,col].plot(t,1000*s['pathnormal_velocity'],label='lateral velocity')
        for k,name in enumerate(FAMILIES):axes[2,col].plot(t,s['truth_loads'][:,k],label='actual '+name)
        for k,name in enumerate(['A','B']):axes[3,col].plot(t,s['previous_belt'][:,k],label='preceding heldbelt '+name)
        axes[4,col].plot(t,s['desired_up_rate'],label='desired-up rate');axes[4,col].plot(t,s['native_up_error'],label='up error(deg)')
        for row in range(5):axes[row,col].axvline(103.9,ls='--',color='black');axes[row,col].grid(alpha=.25);axes[row,col].legend(fontsize=7)
    for row,label in enumerate(['Error(mm)','Cross-pathvelocity(mm/s)','Pressureload(N)','Belt(m/s)','Rate(deg/s) / error(deg)']):axes[row,0].set_ylabel(label)
    for ax in axes[-1]:ax.set_xlabel('Physical time(s); dotted103.9 frame is state before newcommand acts')
    fig.suptitle('I-92 user late-eight observation: saved native logs only; no controller change or dynamics rerun')
    fig.tight_layout(rect=(0,0,1,.97));fig.savefig(out/'late_eight_event.png',dpi=150);fig.savefig(out/'late_eight_event.pdf');plt.close(fig)
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(dict(output=str(out.relative_to(ROOT)),cases={k:v['descriptive_first_crossings'] for k,v in cases.items()})))

if __name__=='__main__':main()
