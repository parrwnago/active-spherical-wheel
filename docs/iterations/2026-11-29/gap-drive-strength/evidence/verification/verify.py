"""Independent I97 metric reduction and streaming explicit-extra audit.

Reuse only our prior independent I95 math and original analytic route. No
primary scorer, observer, controller update, plant or contact query is imported.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,hashlib,shutil
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
OLDMATH=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py'
DEFS=BASE/'evaluation/definitions.json';SETTINGS=BASE/'feature/settings.json'
ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
OLD=ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'
I95DEFS=ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json'
spec=importlib.util.spec_from_file_location('i97_prior_independent_math',OLDMATH)
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s',
      'native_up_error_deg','raw_native_up_error_deg','saved_native_up_error_deg','absolute_tilt_deg',
      'total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(v.clean(x),f,indent=2,allow_nan=False);f.write('\n')
def quickstats(x):return dict(count=len(x),finite_count=len(x),complete=True,rms=float(np.sqrt(np.mean(x*x))),mean=float(np.mean(x)),p95=float(np.percentile(x,95)),maximum=float(np.max(x)))
def quintic(x):
    u=min(1.,max(0.,float(x)));return u**3*(10.-15.*u+6.*u*u)


def command_metrics(p,extra):
    t=p['time_s'];held=p['command_held_after_row'];dt=np.r_[np.diff(t),0.]
    u,r,previous,b=[p[k] for k in ['exact_applied','exact_requested','exact_previous_applied','exact_input_bounds']]
    assert np.isfinite(np.r_[u.ravel(),r.ravel(),previous.ravel(),b.ravel()]).all() and np.all(b>0)
    assert v.exact(previous[1:],u[:-1]) and v.exact(u,np.clip(r,-b,b))
    native=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
    requested=native+extra+sum(p[k] for k in ['exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
    np.testing.assert_allclose(requested,r,atol=1e-11,rtol=0)
    np.testing.assert_allclose(requested+p['exact_clipping_command_delta'],u,atol=1e-11,rtol=0)
    result=dict(final_unheld_excluded=True,held_seconds=float(dt[held].sum()),applied_bounds_ok=bool(np.all(abs(u[held])<=b[held]+1e-12)),
        clip_identity=True,previous_applied_identity=True,requested_peak_abs=np.max(abs(r[held]),axis=0),
        applied_peak_abs=np.max(abs(u[held]),axis=0),dimensional_applied_step_peak=np.max(abs(u[held]-previous[held]),axis=0))
    for name,cap in [('own',b),('original_design',np.broadcast_to([1.5,.6,.6,.3,.3],b.shape))]:
        clipped=abs(r)>cap+1e-12;exceed=abs(u)>cap+1e-12;step=np.linalg.norm((u-previous)/cap,axis=1)
        result[name]=dict(clipped_any_seconds=float(dt[held&clipped.any(axis=1)].sum()),clipped_each_seconds=np.sum(dt[held,None]*clipped[held],axis=0),
            applied_exceeded_any_seconds=float(dt[held&exceed.any(axis=1)].sum()),normalized_step=quickstats(step[held]))
    return result


def stream_features(path,p,cfg):
    n=len(p['time_s']);extra=np.zeros((n,5));rawquat=np.zeros((n,4));previous=np.zeros(3)
    modes=[];changed=[];maxclosure=0.;headroom=opposed=slew_override=0
    native=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
    R=v.rotations(p['exact_qpos'][:,3:7]);index=-1
    with path.open() as f:
        for index,line in enumerate(f):
            assert index<n;row=json.loads(line);assert abs(row['time_s']-p['time_s'][index])<1e-8
            est=row['estimator'];assert est['native_hold_axis']==est['passed_hold_axis']
            np.testing.assert_array_equal(est['normal_after'],p['exact_estimated_normal'][index])
            assert row['native_original_boundary_verified']
            rawquat[index]=row['raw_native_reference_quat']
            np.testing.assert_array_equal(rawquat[index],p['exact_reference_quat'][index])
            if row['variant']=='N':continue
            assert row['variant']=='E' and row['candidate_declared_boundary_verified'];d=row['feature'];dt=cfg['control_dt_s']
            assert d['control_index']==index
            for field,key in [('native_qref','exact_reference_qpos'),('native_vref','exact_reference_qvel'),('native_gain','exact_feedback_gain'),('native_error','exact_error'),('native_feedforward','exact_rolling_feedforward'),('native_feedback_reference_qvel','exact_feedback_reference_qvel')]:
                np.testing.assert_array_equal(d[field],p[key][index])
            np.testing.assert_array_equal(d['native_normal'],p['exact_estimated_normal'][index])
            np.testing.assert_array_equal(d['measured_joint_rates_rad_s'],p['exact_qvel'][index,6:9])
            np.testing.assert_array_equal(d['supplied_inferred_loads_N'],p['exact_estimated_support_loads_N'][index])
            shaft=p['exact_qpos'][index,7];axis=R[index]@np.array([np.cos(shaft),0.,-np.sin(shaft)])
            np.testing.assert_allclose(d['supplied_rim_axis_world'],axis,atol=1e-12,rtol=0)
            np.testing.assert_allclose(d['supplied_body_up_world'],R[index,:,2],atol=1e-12,rtol=0)
            np.testing.assert_allclose(p['exact_lqr_command'][index],-p['exact_feedback_gain'][index]@p['exact_error'][index],atol=1e-11,rtol=0)
            np.testing.assert_allclose(d['native_presync_command'],native[index],atol=1e-11,rtol=0)
            bound=p['exact_input_bounds'][index];budget=.1*bound[:3];rate=1.875*budget/.5
            error=p['exact_feedback_reference_qvel'][index,6:9]-p['exact_qvel'][index,6:9]
            pd=budget*np.tanh(error/.2);np.testing.assert_array_equal(d['joint_rate_error_rad_s'],error)
            np.testing.assert_array_equal(d['instantaneous_pd_torque_Nm'],pd)
            mode=d['mode'];assert mode in ['idle','drive','return','done'];modes.append(mode)
            if mode=='drive':target=quintic((index-d['pulse_start_control_index'])*dt/.5)*pd
            elif mode=='return':target=(1.-quintic((index-d['return_start_control_index'])*dt/.5))*np.asarray(d['return_origin_torque_Nm'])
            else:target=np.zeros(3)
            np.testing.assert_allclose(d['ramped_target_torque_Nm'],target,atol=1e-13,rtol=0)
            np.testing.assert_array_equal(d['previous_extra_torque_Nm'],previous)
            smooth=previous+np.clip(target-previous,-rate*dt,rate*dt)
            np.testing.assert_allclose(d['slew_limited_torque_Nm'],smooth,atol=1e-13,rtol=0)
            feasible=bool(np.all(abs(native[index])<=bound));assert feasible==d['native_presync_feasible']
            expected=np.clip(smooth,np.maximum(-budget,-bound[:3]-native[index,:3]),np.minimum(budget,bound[:3]-native[index,:3])) if feasible else np.zeros(3)
            extra[index]=d['extra_presync_command'];np.testing.assert_allclose(extra[index,:3],expected,atol=1e-13,rtol=0)
            np.testing.assert_array_equal(extra[index,3:],np.zeros(2));assert np.all(abs(extra[index,:3])<=budget+1e-12)
            if feasible:assert np.all(abs(np.asarray(d['used_presync_command']))<=bound+1e-12)
            np.testing.assert_allclose(d['used_presync_command'],native[index]+extra[index],atol=1e-11,rtol=0)
            if mode in ['idle','done']:np.testing.assert_array_equal(extra[index],np.zeros(5))
            headroom+=int(d['headroom_projection_changed']);opposed+=int(d['instantaneous_tracking_direction_opposed']);slew_override+=int(d['actual_extra_slew_exceeded'])
            if np.any(extra[index]):changed.append(index)
            previous=extra[index,:3].copy()
            maxclosure=max(maxclosure,float(np.max(abs(np.asarray(d['native_presync_command'])+extra[index]-d['used_presync_command']))))
    assert index+1==n
    transitions=[]
    for i,mode in enumerate(modes):
        if i==0 or mode!=modes[i-1]:transitions.append(dict(time_s=float(p['time_s'][i]),mode=mode))
    audit=dict(rows=n,all_scope_checks_passed=True,feature_changed_rows=len(changed),headroom_rows=headroom,opposed_tracking_rows=opposed,extra_slew_override_rows=slew_override,mode_transitions=transitions)
    extra_audit=dict(extra_command_rows=len(changed),first_extra_s=float(p['time_s'][changed[0]]) if changed else None,
        last_extra_s=float(p['time_s'][changed[-1]]) if changed else None,extra_peak_abs=np.max(abs(extra),axis=0),
        extra_component_rms=np.sqrt(np.mean(extra*extra,axis=0)),command_closure_max_abs=maxclosure,
        native_lqr_field_preserved=True,extra_recorded_separately=True)
    return rawquat,extra,audit,extra_audit


def summarize(p,s,d,extra,extra_audit):
    t=p['time_s'];windows=dict(whole=[0,45],local=d['gap']['local_window_s'],**d.get('diagnostic_windows',{}),followup=d['gap']['followup_window_s']);result={}
    for name,(lo,hi) in windows.items():
        local=v.mask(t,lo,hi);result[name]={}
        for key in KEYS:
            valid=local.copy()
            if key.startswith('acceleration'):valid[:10]=False;valid[10:] &= local[:-10]
            result[name][key]=v.stats(t,s[key],valid)
    low=v.mask(t,*d['gap']['local_window_s'],False)&(s['xy_speed_m_s']<.001)&(s['desired_speed_m_s']>.01);spans=v.spans(t,low)
    return dict(windows=result,end={key:float(s[key][-1]) for key in KEYS},commands=command_metrics(p,extra),extra_ledger=extra_audit,
        low_motion_spans=spans,longest_stall_s=max([x['span_s'] for x in spans],default=0.),low_motion_exposure_s=float(np.r_[np.diff(t),0.][low].sum()),goal_and_settling_evaluated=False)


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    files=[Path(__file__),OLDMATH,ROUTE,DEFS,SETTINGS,HERE/'test_contracts.py',BASE/'feature/frozen_stage01/receipt.json',I95DEFS]
    d=json.loads(DEFS.read_text());old=json.loads(I95DEFS.read_text())
    assert d['shared_safety']==old['shared_safety']
    assert {k:x for k,x in d['gap'].items() if k!='candidate'}=={k:x for k,x in old['gap'].items() if k!='candidate'}
    save(out/'registration.json',dict(iteration='I-97',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},old_input={str(OLD.relative_to(ROOT)):binding(OLD)},definitions=d,settings=json.loads(SETTINGS.read_text()),new_physics_arrays_opened=False,scope='Independent direct formulas with streaming feature audit; reuse own prior independent I95 math, no primary scorer imported.'))
    for p in files:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)


def run(a):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    for name,b in {**reg['sources'],**reg['old_input']}.items():assert binding(ROOT/name)==b,name
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);paths={}
    for label,outer in [('native',a.native.resolve()),('candidate',a.candidate.resolve())]:
        inner=outer/'child/campaign/runs/eight_p090_N';paths[label]=dict(precision=inner/'precision.npz',feature=outer/'feature_rows.jsonl',outcome=outer/'outcome.json',substeps=outer/'substeps.npz')
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for g in paths.values() for p in g.values()}))
    data={k:v.load(g['precision']) for k,g in paths.items()};old=v.load(OLD);t=data['native']['time_s'];assert len(t)==9001
    expected={k:x[:9001].copy() for k,x in old.items()};expected['command_held_after_row'][-1]=False
    parity={k:v.exact(data['native'][k],x) for k,x in expected.items()};assert len(parity)==79 and all(parity.values())
    n=len(data['candidate']['time_s']);assert np.array_equal(t[:n],data['candidate']['time_s'])
    spec=importlib.util.spec_from_file_location('i97_independent_route',ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('eight')
    line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    report=dict(iteration='I-97',feature='gap',native_all79_parity=[dict(field=k,bit_exact=x) for k,x in parity.items()],feature_audits={},substep_audits={})
    signals={}
    for label,p in data.items():
        np.testing.assert_array_equal(p['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(len(p['time_s']),1)))
        rawquat,extra,audit,ea=stream_features(paths[label]['feature'],p,reg['settings']);report['feature_audits'][label]=audit
        tiny=[dict(raw_native_reference_quat=x) for x in rawquat]
        s=v.series(p,tiny,line,{k:x[:len(p['time_s'])] for k,x in data['native'].items()});signals[label]=s
        report[label]=summarize(p,s,reg['definitions'],extra,ea)
        sub=v.load(paths[label]['substeps']);indices=np.rint(sub['control_start_time_s']/.005).astype(int)
        assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][indices])
        assert np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['native_observer_update_count']==1)
        report['substep_audits'][label]=dict(rows=len(sub['time_s']),actual_held_input_matches=True)
    differences={k:v.firstdiff(data['native'][k][:n],data['candidate'][k]) for k in expected}
    firstcmd=differences['exact_applied'];first=min([x for x in differences.values() if x is not None],default=None)
    if first is not None:
        for key in expected:assert v.exact(data['native'][key][:first],data['candidate'][key][:first]),key
    if firstcmd is not None:
        for key in v.PHYSICAL:assert v.exact(data['native'][key][:firstcmd+1],data['candidate'][key][:firstcmd+1]),key
    report['first_difference_s']={key:None if i is None else float(t[i]) for key,i in differences.items()}
    assert report['first_difference_s']['exact_applied']==report['candidate']['extra_ledger']['first_extra_s']
    cout=json.loads(paths['candidate']['outcome'].read_text())
    if n<9001:
        assert not cout['physical_horizon_reached'];checks=[];decision='STOP_FEATURE_EARLY_PHYSICAL_STOP';passed=False
    else:
        checks=v.gates('gap',report['native'],report['candidate'],reg['definitions'])
        failure=cout['physical_failure'];checks.append(dict(name='no_physical_failure',actual=failure,limit=None,passed=failure is None))
        passed=all(c['passed'] for c in checks);decision='DESCRIPTIVE_BENEFIT_AND_SAFETY_PASS_REQUIRES_ROOT_REVIEW' if passed else 'STOP_FEATURE_INITIAL_REGRESSION'
    report.update(checks=checks,decision=decision,paired_initial_gate_passed=passed,default_adoption=False,combination_tested=False)
    save(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{label+'__'+key:x for label,s in signals.items() for key,x in s.items()})
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in out.iterdir() if p.is_file()}))
    print(json.dumps(v.clean(dict(decision=decision,failed=[x for x in checks if not x['passed']],first_extra_s=report['candidate']['extra_ledger']['first_extra_s']))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register',action='store_true');p.add_argument('--native',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register:register()
    else:run(a)
