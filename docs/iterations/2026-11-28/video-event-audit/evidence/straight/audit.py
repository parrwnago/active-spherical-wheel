"""I92 straight video-frame audit. Recorded data and contact-disabled algebra only."""
from contextlib import ExitStack
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse, hashlib, importlib.util, json, shutil, sys
import numpy as np

ROOT=Path('/home/parrwnago/active-spherical-wheel')
OUT=Path(__file__).resolve().parent
BASE=ROOT/'results/baseline_trajectory_suite_20261128'
OLD=ROOT/'results/tangent_heading_routes_20261127'
HIST=ROOT/'results/baseline_deviation_cause_20261127'
CASES=['straight_m100_N','straight_p030_N','straight_p090_N']
FAMILIES=['shell_A','shell_B','belt_A','belt_B']
TIMES=[16.,18.,20.,20.4,20.430,20.585,20.65,20.8,21.040,21.25,22.4,22.635,24.,25.]
SEAL='717386a32e0dc91392128906a0f2945210368ff52b8d3ff2a826c020d67418dd'

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def safe(v):
    if isinstance(v,dict):return {str(k):safe(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [safe(x) for x in v]
    if isinstance(v,np.ndarray):return safe(v.tolist())
    if isinstance(v,np.generic):return safe(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v
def write(p,d):
    with p.open('x') as f:json.dump(safe(d),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def casepath(case):return BASE/'campaign/runs'/case/'child/campaign/runs'/case
def register():
    sealpath=BASE/'campaign/outputs_sealed.json'
    assert sha(sealpath)==SEAL
    seal=json.loads(sealpath.read_text())
    inputs=[sealpath,HIST/'kinematics/reconstruct.py',ROOT/'ITERATION_LOG.md']
    for case in CASES:
        for name in ['precision.npz','rollout.npz','provenance.json','summary.json']:
            p=casepath(case)/name; b=seal['files'][str(p.relative_to(BASE))]
            assert sha(p)==b['sha256'] and p.stat().st_size==b['bytes']
            inputs.append(p)
        old=OLD/'campaign/runs'/case
        for name in ['precision.npz','provenance.json']:
            if (old/name).exists():inputs.append(old/name)
    for variant in ['native24','one_pulse','cluster_cap5']:
        inputs.append(HIST/'component_audit/causal_branches_stage01'/variant/'child/campaign/runs/straight_m100_N/precision.npz')
    sources=[Path(__file__).resolve(),ROOT/'config/model.yaml']+sorted((ROOT/'src/spherical_wheel').rglob('*.py'))
    for p in sources:
        q=OUT/'registered_source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
    write(OUT/'registered_before_reduction.json',dict(iteration='I-92',utc=datetime.now(timezone.utc).isoformat(),
      inputs={str(p.relative_to(ROOT)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in inputs},
      sources={str(p.relative_to(ROOT)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sources},
      fixed_cases=CASES,window_s=[16.,25.],fixed_times_s=TIMES,
      no_physics=True,no_controller_or_observer_updates=True,
      question='Was sideways departure in straight at20.80/22.40 caused by loaded belt drive, leaning/contact geometry, contact misassignment, or large joint references?',
      chronology='State at rowt follows previous_applied; emitted command at rowt acts afterward. Positive-pressure family aggregates are instantaneous last-solve diagnostics, not full5ms force history.',
      historical_caveat='I77 causal cluster test used old.30 beltcap. I91 current has.60 operating cap. Compare exact prefix; do not transfer complete counterfactual after traces differ.'))
def verify():
    r=json.loads((OUT/'registered_before_reduction.json').read_text())
    for group in ['inputs','sources']:
        for rel,b in r[group].items():
            p=ROOT/rel
            # ITERATION_LOG is parent-owned and may be appended during parallel audit.
            if rel=='ITERATION_LOG.md':continue
            assert p.stat().st_size==b['bytes'] and sha(p)==b['sha256'],rel
    return r
def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def first_difference(a,b,t):
    n=min(len(a),len(b)); diff=np.any((a[:n]!=b[:n]).reshape(n,-1),axis=1);ids=np.flatnonzero(diff)
    return dict(prefix_rows=int(ids[0]) if len(ids) else n,first_difference_s=float(t[ids[0]]) if len(ids) else None,
                max_abs=float(np.max(abs(a[:n]-b[:n]))),compared_rows=n)
def rot(q):
    w,x,y,z=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)
def run():
    verify();sys.path.insert(0,str(ROOT/'src'))
    import mujoco
    from spherical_wheel.mirror import StateMirror
    from spherical_wheel.model import load_config
    from spherical_wheel.contact_sensing import SupportLocator,measure_records
    spec=importlib.util.spec_from_file_location('i77map',HIST/'kinematics/reconstruct.py');oldhelper=importlib.util.module_from_spec(spec);spec.loader.exec_module(oldhelper)
    calls=[]
    def forbidden(*a,**kw):calls.append(True);raise AssertionError('Forbidden physics/contact API')
    out={}; plotdata={}
    with ExitStack() as guards:
        for name in ['mj_step','mj_step1','mj_step2','mj_collision','mj_contactForce']:guards.enter_context(patch.object(mujoco,name,forbidden))
        mirror=StateMirror(load_config(casepath(CASES[0])/'source_snapshot/config/model.yaml'),OUT/'known_model')
        mirror.bounds[3:]=.6
        radius=float(mirror.config['geometry']['sphere_radius_m']);weight=float(mirror.model.body_subtreemass[mirror.fork_id])*abs(float(mirror.config['simulation']['gravity_m_s2'][2]))
        locator=SupportLocator(mirror.model,mirror.fork_id,radius,float(mirror.config['contact']['friction'][0]),.05*weight)
        for case in CASES:
            d=load(casepath(case)/'precision.npz');r=load(casepath(case)/'rollout.npz');t=d['time_s'];dt=float(np.median(np.diff(t)));sel=(t>=16-1e-9)&(t<=25+1e-9);idx=np.flatnonzero(sel)
            assert np.array_equal(t.astype(np.float32),r['time_s'])
            direction=np.array([np.cos(np.radians(113)),np.sin(np.radians(113))]);normal=np.array([-direction[1],direction[0]])
            q=d['exact_qpos'];v=d['exact_qvel'];R=rot(q[:,3:7]);up=R[:,:,2];w=np.einsum('nij,nj->ni',R,v[:,3:6]);rup=rot(d['exact_reference_quat'])[:,:,2]
            geo=(q[:,:2]-d['exact_reference_xy'])@normal;crossv=v[:,:2]@normal;alongv=v[:,:2]@direction
            lean=np.degrees(np.arccos(np.clip(up[:,2],-1,1)));up_err=np.degrees(np.arccos(np.clip(np.sum(up*rup,axis=1),-1,1)))
            # World-up-vector change due to measured base angular motion; actual kinematics, not actuator causal attribution.
            updot=np.cross(w,up);signed_up=up[:,:2]@normal;cross_uprate=updot[:,:2]@normal
            blocks=['equilibrium','rolling_feedforward','support','lqr','transition','heading','fade','clipping']
            keys=['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta']
            sumreq=sum(d[k] for k in keys[:-1]);sumapply=sumreq+d[keys[-1]]
            closure=dict(request_max_abs=float(np.max(abs(sumreq-d['exact_requested']))),applied_max_abs=float(np.max(abs(sumapply-d['exact_applied']))))
            assert closure['request_max_abs']<1e-10 and closure['applied_max_abs']<1e-10
            truth=d['truth_patch_loads_N'];infer=d['exact_estimated_support_loads_N'];prev=d['exact_previous_applied'];emitted=d['exact_applied']
            # Exact previous input must be the preceding emitted command (apart from first row).
            assert np.array_equal(prev[1:],emitted[:-1])
            map_condition=np.full(len(t),np.nan);minimum_angle=np.full(len(t),np.nan);map_ref=np.full((len(t),5),np.nan);maxloaderr=maxpointerr=0.;snapshots=[]
            fixed=set(int(np.argmin(abs(t-x))) for x in TIMES)
            for k in idx:
                mirror.set_state(q[k],v[k],t[k],prev[k]);assert mirror.data.ncon==0 and mirror.terrain is None
                wrench=d['exact_observer_wrench'][k];records=locator.records(mirror.data,wrench[:3],wrench[3:]);measure=measure_records(mirror,records)
                loads=np.array([measure['loads_N'][f] for f in FAMILIES]);maxloaderr=max(maxloaderr,float(np.max(abs(loads-infer[k]))));maxpointerr=max(maxpointerr,float(np.max(abs(measure['point_m']-d['exact_estimated_contact_point_m'][k]))))
                matrix,target,detail,jac=oldhelper.build_map(mirror,records,d['exact_reference_velocity_m_s'][k],mujoco);solution=oldhelper.solve_map(matrix,target)
                map_condition[k]=solution['condition_resolved'];map_ref[k]=solution['allocated']
                angles=[a['acute_collinearity_angle_deg'] for x in detail for a in x['active_direction_angles']];minimum_angle[k]=min(angles,default=np.nan)
                if k in fixed:
                    totaltruth=float(truth[k].sum());totalinfer=float(infer[k].sum());pk=max(k-1,0)
                    byblock={name:d[key][pk] for name,key in zip(blocks,keys)}
                    # Error vector [position3,orientation3,hingeangle3,linearvel3,angularvel3,hingerate3].
                    feedbackparts={name:-d['exact_feedback_gain'][pk,:,s]@d['exact_error'][pk,s] for name,s in [('position',slice(0,3)),('orientation',slice(3,6)),('joint_angle',slice(6,9)),('translation_velocity',slice(9,12)),('body_angular_velocity',slice(12,15)),('joint_velocity',slice(15,18))]}
                    snapshots.append(dict(time_s=t[k],cross_error_mm=1000*geo[k],cross_velocity_m_s=crossv[k],along_velocity_m_s=alongv[k],body_xy_velocity_m_s=v[k,:2],total_body_angular_speed_deg_s=np.degrees(np.linalg.norm(w[k])),world_angular_velocity_deg_s=np.degrees(w[k]),body_tilt_deg=lean[k],reference_up_error_deg=up_err[k],signed_cross_up_component=signed_up[k],signed_cross_up_component_rate_s_inv=cross_uprate[k],
                      truth_positive_pressure_loads_N=truth[k],inferred_loads_N=infer[k],truth_dominant=FAMILIES[int(np.argmax(truth[k]))] if totaltruth>0 else None,inferred_dominant=FAMILIES[int(np.argmax(infer[k]))] if totalinfer>0 else None,truth_total_load_N=totaltruth,inferred_total_load_N=totalinfer,
                      previous_held_input=prev[k],new_emitted_input=emitted[k],preceding_command_time_s=t[pk],preceding_command_blocks=byblock,preceding_lqr_error_parts=feedbackparts,feedback_parts_sum_error=float(np.max(abs(sum(feedbackparts.values())-d['exact_lqr_command'][pk]))),
                      preceding_requested_input=d['exact_requested'][pk],current_raw_drive_reference=d['exact_allocation_drive_reference'][k],current_feedback_joint_reference=d['exact_feedback_reference_qvel'][k,6:9],current_measured_joint_rates=v[k,6:9],current_reference_velocity_m_s=d['exact_reference_velocity_m_s'][k],map_condition=map_condition[k],minimum_active_direction_acute_angle_deg=minimum_angle[k],reconstructed_allocation=map_ref[k],map=matrix,map_details=detail,
                      estimated_point_error_to_pressure_equivalent_mm=1000*np.linalg.norm(d['exact_estimated_contact_point_m'][k]-d['truth_equivalent_point_m'][k]),rollout_netcontact_force_N=r['contact_force_N'][k],rollout_netcontact_moment_Nm=r['contact_moment_Nm'][k],rollout_slip_speed_m_s=r['slip_speed_m_s'][k]))
            # Fixed registered-window extrema; descriptive sample timings, not causal labels.
            def extreme(a,absolute=False):
                k=idx[np.argmax(abs(a[idx]) if absolute else a[idx])];return dict(time_s=t[k],value=a[k],row=int(k))
            large=idx[np.max(abs(d['exact_allocation_drive_reference'][idx,:3]),axis=1)>20]
            beltnonzero=(abs(prev[:,3:])>1e-8);loaded=truth[:,2:]>0
            overlap={FAMILIES[j+2]:dict(positive_pressure_rows=int(np.sum(sel&loaded[:,j])),nonzero_previous_command_rows=int(np.sum(sel&beltnonzero[:,j])),both_rows=int(np.sum(sel&loaded[:,j]&beltnonzero[:,j])),max_abs_previous_command=float(np.max(abs(prev[idx,3+j])))) for j in range(2)}
            oldpath=OLD/'campaign/runs'/case/'precision.npz';comparison=None
            if oldpath.exists():
                old=load(oldpath);comparison={key:first_difference(d[key],old[key],t) for key in ['exact_qpos','exact_qvel','exact_applied','exact_previous_applied','exact_requested','exact_allocation_drive_reference','truth_patch_loads_N']}
            out[case]=dict(command_ledger_closure=closure,window_s=[16.,25.],rows=len(idx),truth_previous_belt_overlap=overlap,
              reconstructed_load_max_abs_error_N=maxloaderr,reconstructed_point_max_abs_error_m=maxpointerr,
              maximum_abs_cross_error_mm=extreme(1000*geo,True),maximum_abs_cross_velocity_m_s=extreme(crossv,True),maximum_tilt_deg=extreme(lean),maximum_reference_up_error_deg=extreme(up_err),maximum_joint_reference_rad_s=extreme(np.max(abs(d['exact_allocation_drive_reference'][:,:3]),axis=1)),
              maximum_map_condition=extreme(np.nan_to_num(map_condition,nan=0)),large_joint_reference_times_s=t[large],old_030_vs_current_060=comparison,snapshots=snapshots)
            plotdata[case]=dict(t=t[idx],cross_mm=1000*geo[idx],cross_v=crossv[idx],truth=truth[idx],inferred=infer[idx],previous_belts=prev[idx,3:],joint_ref=d['exact_allocation_drive_reference'][idx,:3],joint_rate=v[idx,6:9],condition=map_condition[idx],tilt=lean[idx],up_error=up_err[idx],uprate=cross_uprate[idx],angular_deg_s=np.degrees(np.linalg.norm(w[idx],axis=1)))
            print(case,json.dumps(safe({k:out[case][k] for k in ['maximum_abs_cross_error_mm','maximum_abs_cross_velocity_m_s','maximum_joint_reference_rad_s','large_joint_reference_times_s','old_030_vs_current_060']})),flush=True)
    # Historical intervention summaries are independent old.30 experiments, explicitly separated.
    historical={}
    for variant in ['native24','one_pulse','cluster_cap5']:
        h=load(HIST/'component_audit/causal_branches_stage01'/variant/'child/campaign/runs/straight_m100_N/precision.npz');tt=h['time_s'];direction=np.array([np.cos(np.radians(113)),np.sin(np.radians(113))]);normal=np.array([-direction[1],direction[0]]);g=abs((h['exact_qpos'][:,:2]-h['exact_reference_xy'])@normal);s=(tt>=20.4)&(tt<=24.+1e-8)
        historical[variant]=dict(window_peak_cross_mm=1000*float(max(g[s])),fixed_times={str(x):1000*float(g[int(np.argmin(abs(tt-x)))]) for x in [20.650,22.635,24.]})
    verify()
    write(OUT/'report.json',dict(iteration='I-92',cases=out,historical_I77_old030_only=historical,forbidden_api_calls=len(calls),no_physics_or_controller_updates=True,family_order=FAMILIES,
      interpretation_limits=['Snapshot positive-pressure loads are last-solve aggregates, not full5ms contactforces.','Nonzero beltcommand on a pressure-unloaded belt does not establish driven traction.','Kinematics and chronology cannot isolate complete physical cause without executed counterfactual; the historical I77intervention uses old.30cap and applies only through verified commonprefix.','Configuration is generated known-model geometry. Native allocation uses measured currentpose and observer wrench; no new terrain or solver queries.']))
    np.savez_compressed(OUT/'plot_arrays.npz',**{case+'__'+key:value for case,items in plotdata.items() for key,value in items.items()})
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(5,3,figsize=(14,13),sharex=True)
    for c,case in enumerate(CASES):
        p=plotdata[case];tt=p['t'];axes[0,c].set_title(case.replace('straight_',''))
        axes[0,c].plot(tt,p['cross_mm'],label='cross-track mm');axes[0,c].plot(tt,1000*p['cross_v'],label='cross-speed mm/s',alpha=.7)
        for j,name in enumerate(FAMILIES):axes[1,c].plot(tt,p['truth'][:,j],label=name)
        for j in range(2):axes[2,c].plot(tt,p['previous_belts'][:,j],label='previous belt'+('A' if j==0 else 'B'))
        for j in range(3):axes[3,c].plot(tt,p['joint_ref'][:,j],label='refjoint'+str(j))
        axes[4,c].plot(tt,p['tilt'],label='tilt deg');axes[4,c].plot(tt,p['up_error'],label='up-error deg');axes[4,c].plot(tt,p['angular_deg_s'],label='angular deg/s',alpha=.65)
        for ax in axes[:,c]:
            for x in [20.8,22.4]:ax.axvline(x,color='black',ls=':',lw=.8)
            ax.grid(alpha=.2)
        axes[-1,c].set_xlabel('Recorded physical time(s)')
    for r,label in enumerate(['Cross track and speed','Truth pressure load(N)','Held belt speed(m/s)','Raw hinge references(rad/s)','Attitude and angular motion']):axes[r,0].set_ylabel(label);axes[r,2].legend(loc='upper right',fontsize=7)
    fig.suptitle('I92 straight video event audit: recorded states, preceding inputs, instantaneous pressure truth\nDotted20.80/22.40s are supplied frames; emitted commands act after state. No physics rerun.',fontsize=12);fig.tight_layout(rect=[0,0,1,.95]);fig.savefig(OUT/'straight_event_timeline.png',dpi=150);plt.close(fig)
    files=[p for p in OUT.rglob('*') if p.is_file() and p.name!='artifact_manifest.json']
    write(OUT/'artifact_manifest.json',dict(files={str(p.relative_to(OUT)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in files}))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--run',action='store_true');a=p.parse_args()
    if a.register:register()
    if a.run:run()
