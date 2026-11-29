"""Independent I99 prefix/full performance and streaming two-consumer audit.

No primary scorer, controller/observer update or dynamics is imported. Reuse our
prior independent I95/I97 arithmetic and the original analytic route only.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,hashlib,shutil,xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
PRIOR=ROOT/'results/gap_drive_strength_20261129/verification/verify.py'
spec=importlib.util.spec_from_file_location('i99_prior_independent',PRIOR);w=importlib.util.module_from_spec(spec);spec.loader.exec_module(w);v=w.v
DEFS=BASE/'evaluation/definitions.json';SETTINGS=BASE/'feature/settings.json';I91=ROOT/'results/baseline_trajectory_suite_20261128'
OLDN=I91/'campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'
OLDROOT=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/eight_p090_G/child/campaign'
OLDG=OLDROOT/'runs/eight_p090_N/precision.npz';XML=OLDROOT/'_workspaces/eight_p090_N/mirror/model.xml'
CONFIG=OLDROOT/'_workspaces/eight_p090_N/flat/model_config.json';OLDPARAM=OLDROOT/'runs/eight_p090_N/summary.json'
I91DEFS=I91/'evaluation/definitions.json';BANK=ROOT/'generated/offroad/flat/control_schedule.npz'
COMPONENTS=['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta']


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(v.clean(x),f,indent=2,allow_nan=False);f.write('\n')
def prefix(p):
    out={k:x[:9001].copy() for k,x in p.items()};out['command_held_after_row'][-1]=False;return out
def multiply(a,b):
    return np.r_[a[0]*b[0]-a[1:]@b[1:],a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:],b[1:])]
def tilt(normal,accel,constants):
    lean=np.asarray(accel)/constants['gravity']-constants['lean_gain']*constants['lean_factor']*np.asarray(normal)[:2]
    size=np.linalg.norm(lean);limit=np.sin(np.radians(constants['max_lean_deg']))
    if size>limit:lean=lean*limit/size;size=limit
    vector=np.zeros(3) if size<1e-12 else np.arcsin(size)*np.r_[-lean[1],lean[0],0.]/size
    theta=np.linalg.norm(vector)
    return np.r_[np.cos(theta/2),vector*(.5 if theta<1e-12 else np.sin(theta/2)/theta)]
def lean_compose(q,delivered):
    vector=np.r_[-delivered[1],delivered[0],0.];theta=np.linalg.norm(vector)
    return multiply(np.r_[np.cos(theta/2),vector*(.5 if theta<1e-12 else np.sin(theta/2)/theta)],q)
def support(normal,loads,R,shaft,constants):
    axis=R@np.array([np.cos(shaft),0.,-np.sin(shaft)]);total=sum(loads);out=np.zeros(5);lever=constants['weight_N']*constants['radius_m']
    out[0]=lever*np.cross(R[:,1],normal)[2]
    if total>1e-6:
        torque=lever*np.cross(axis,normal)[2];out[1]=torque*loads[0]/total;out[2]=torque*loads[1]/total
    return constants['support_feedforward']*out


def stream(path,p,constants):
    n=len(p['time_s']);rawq=np.zeros((n,4));R=v.rotations(p['exact_qpos'][:,3:7])
    previous_control=None;active=False;activation=None;heldloads=None;changes=[];rows=0;maxsupport=0.;maxnormal=0.
    for i,line in enumerate(path.open()):
        assert i<n;rows+=1;row=json.loads(line);assert abs(row['time_s']-p['time_s'][i])<1e-8
        est=row['estimator'];assert est['native_hold_axis']==est['passed_hold_axis']
        np.testing.assert_array_equal(est['normal_after'],p['exact_estimated_normal'][i])
        rawq[i]=row['raw_native_reference_quat'];arm=row['variant']
        loads=p['exact_estimated_support_loads_N'][i]
        if sum(loads)>.001:heldloads=loads.copy()
        usedloads=loads if heldloads is None else heldloads
        assert np.all(abs(p['exact_applied'][i])<=p['exact_input_bounds'][i]+1e-12)
        if arm=='N':assert row['native_original_boundary_verified'];np.testing.assert_array_equal(rawq[i],p['exact_reference_quat'][i]);continue
        assert row['candidate_declared_boundary_verified'];d=row['feature']
        np.testing.assert_array_equal(d['native_vref'],p['exact_reference_qvel'][i])
        np.testing.assert_array_equal(d['native_reference_quat'],rawq[i])
        np.testing.assert_array_equal(d['supplied_normal_world'],p['exact_estimated_normal'][i])
        assert d['estimator_normal_unchanged'] and d['rolling_feedforward_unchanged']
        assert np.linalg.norm(d['offset_rad'])<=np.radians(2.5)+1e-12
        assert np.linalg.norm(d['offset_rate_rad_s'])<=np.radians(.8)+1e-10
        if arm=='G':
            expected=lean_compose(rawq[i],np.asarray(d['delivered_offset_rad']))
            np.testing.assert_allclose(expected,p['exact_reference_quat'][i],atol=1e-11,rtol=0)
            continue
        assert arm=='H';f=d['normal_conditioner'];raw=p['exact_estimated_normal'][i];control=np.asarray(d['control_normal'])
        assert f['control_index']==i
        initializing=not active and d['mode']=='shift'
        if initializing:active=True;activation=i
        assert f['active']==active and f['initialized_now']==initializing and f['activation_control_index']==activation
        expected_control=raw.copy() if not active or initializing else previous_control+.005/.205*(raw-previous_control)
        if active and not initializing:expected_control/=np.linalg.norm(expected_control)
        discrepancy=float(np.max(abs(expected_control-control)));maxnormal=max(maxnormal,discrepancy)
        np.testing.assert_allclose(control,expected_control,atol=1e-14,rtol=0)
        np.testing.assert_array_equal(d['raw_normal'],raw)
        previous_control=control.copy()
        if not np.array_equal(raw,control):changes.append(i)
        np.testing.assert_array_equal(d['used_gain'],p['exact_feedback_gain'][i]);np.testing.assert_array_equal(d['used_error'],p['exact_error'][i])
        np.testing.assert_array_equal(d['feedback_reference_qvel'],p['exact_feedback_reference_qvel'][i])
        np.testing.assert_array_equal(d['native_rolling_feedforward'],p['exact_rolling_feedforward'][i])
        np.testing.assert_allclose(p['exact_feedback_reference_qvel'][i,2],-raw[:2]@p['exact_reference_qvel'][i,:2]/max(raw[2],.2),atol=1e-12,rtol=0)
        assert d['original_feedback_calls']==d['original_support_consumer_calls']==d['original_reference_construction_calls']==1
        assert d['observer_or_preview_calls_added']==0
        np.testing.assert_allclose([d['support_loads_N'][name] for name in ['shell_A','shell_B','belt_A','belt_B']],usedloads,atol=1e-12,rtol=0)
        shaft=p['exact_qpos'][i,7];raw_support=support(raw,usedloads,R[i],shaft,constants);used_support=support(control,usedloads,R[i],shaft,constants)
        maxsupport=max(maxsupport,float(np.max(abs(used_support-p['exact_support_command'][i]))))
        np.testing.assert_allclose(d['raw_native_support_command'],raw_support,atol=1e-11,rtol=0)
        np.testing.assert_allclose(d['used_support_command'],used_support,atol=1e-11,rtol=0)
        np.testing.assert_allclose(p['exact_support_command'][i],used_support,atol=1e-11,rtol=0)
        a=p['exact_reference_acceleration_m_s2'][i];qr=tilt(raw,a,constants);qc=tilt(control,a,constants)
        equilibrium=multiply(rawq[i],np.r_[qr[0],-qr[1:]])
        base=multiply(equilibrium,qc)
        np.testing.assert_allclose(d['control_base_reference_quat'],base,atol=1e-11,rtol=0)
        usedq=lean_compose(base,np.asarray(d['delivered_offset_rad']))
        rawG=lean_compose(rawq[i],np.asarray(d['unconditioned_G_delivered_offset_rad']))
        np.testing.assert_allclose(p['exact_reference_quat'][i],usedq,atol=1e-11,rtol=0)
        np.testing.assert_allclose(d['unconditioned_G_reference_quat'],rawG,atol=1e-11,rtol=0)
        np.testing.assert_allclose(d['delivered_offset_rad'],float(d['geometric_projection_scale'])*np.asarray(d['offset_rad']),atol=1e-12,rtol=0)
        np.testing.assert_allclose(d['unconditioned_G_delivered_offset_rad'],float(d['unconditioned_G_projection_scale'])*np.asarray(d['offset_rad']),atol=1e-12,rtol=0)
        np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
    assert rows==n
    return rawq,dict(rows=rows,scope_passed=True,activation_s=None if activation is None else float(p['time_s'][activation]),
        conditioned_normal_rows=len(changes),first_conditioned_normal_s=float(p['time_s'][changes[0]]) if changes else None,
        filter_formula_max_abs=maxnormal,support_formula_max_abs=maxsupport)


def prefix_score(p,s,d):
    result={};windows=dict(whole=[0,45],local=d['gap']['local_window_s'],**d.get('diagnostic_windows',{}),followup=d['gap']['followup_window_s'])
    for name,(lo,hi) in windows.items():
        m=v.mask(p['time_s'],lo,hi);result[name]={}
        for key in w.KEYS:
            valid=m.copy()
            if key.startswith('acceleration'):valid[:10]=False;valid[10:] &= m[:-10]
            result[name][key]=v.stats(p['time_s'],s[key],valid)
    t=p['time_s'];low=v.mask(t,25,40,False)&(s['xy_speed_m_s']<.001)&(s['desired_speed_m_s']>.01);runs=v.spans(t,low)
    closure=sum(p[k] for k in COMPONENTS)-p['exact_applied'];assert np.max(abs(closure))<1e-11
    return dict(windows=result,commands=w.command_metrics(p,np.zeros((len(t),5))),end={k:float(s[k][-1]) for k in w.KEYS},
        low_motion_spans=runs,longest_stall_s=max([x['span_s'] for x in runs],default=0.),low_motion_exposure_s=float(np.r_[np.diff(t),0.][low].sum()),
        goal_and_settling_evaluated=False,command_closure_max_abs=float(np.max(abs(closure))))


def strict(p,s,summary,d,raw_target=False):
    t=p['time_s'];full=v.mask(t,0,133);moving=v.mask(t,3,123,False);final=v.mask(t,131,133)
    up=s['raw_native_up_error_deg'] if raw_target else s['native_up_error_deg']
    high=lambda x,m:float(np.max(x[m]));rms=lambda x,m:float(np.sqrt(np.mean(x[m]**2)))
    tracking=dict(moving_geometric_rms_m=rms(s['geometric_error_m'],moving),moving_geometric_peak_m=high(s['geometric_error_m'],moving),moving_timed_rms_m=rms(s['timed_error_m'],moving),full_timed_peak_m=high(s['timed_error_m'],full),final_goal_error_m=float(s['goal_distance_m'][-1]))
    attitude=dict(native_up_peak_deg=high(up,full),native_up_rms_deg=rms(up,full),absolute_tilt_peak_deg=high(s['absolute_tilt_deg'],full))
    acc=np.isfinite(s['acceleration_50ms_3d_m_s2'])&full
    motion=dict(planar_speed_peak_m_s=high(s['xy_speed_m_s'],full),acceleration_50ms_3d_peak_m_s2=high(s['acceleration_50ms_3d_m_s2'],acc),total_angular_speed_peak_rad_s=high(s['total_angular_speed_rad_s'],full),world_z_speed_peak_rad_s=high(s['world_z_speed_abs_rad_s'],full),accumulated_abs_world_z_rotation_rad=float(np.trapz(s['world_z_speed_abs_rad_s'][full],t[full])))
    cfg=d['settling'];complete=len(t)==26601 and abs(t[-1]-133)<1e-8 and summary.get('completed') and summary.get('failure') is None
    pose=(s['goal_distance_m']<=cfg['goal_distance_m']+1e-12)&(s['xy_speed_m_s']<=cfg['xy_speed_m_s']+1e-12)&(up<=cfg['native_up_error_deg']+1e-12)&(s['absolute_tilt_deg']<=cfg['absolute_tilt_deg']+1e-12)
    finalcomplete=final.sum()==401;stop=bool(finalcomplete and np.all(pose[final]));spin=bool(finalcomplete and np.all(s['total_angular_speed_rad_s'][final]<=cfg['total_angular_speed_rad_s']+1e-12))
    checks=[dict(name='complete_no_physical_failure',actual=bool(complete),limit=True,passed=bool(complete))]
    for key,limit in d['practical_screen'].items():
        value={**tracking,**attitude,**motion}[key];checks.append(dict(name=key,actual=value,limit=limit,passed=value<=limit+1e-12))
    checks.extend([dict(name='final2s_position_speed_balance',actual=stop,limit=True,passed=stop),dict(name='final2s_full_platform_rotation',actual=spin,limit=True,passed=spin)])
    finalvalues={k:(up if k=='native_up_error_deg' else s[k])[final] for k in ['goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s']}
    return dict(rows=len(t),tracking=tracking,attitude=attitude,motion=motion,performance_checks=checks,performance_passed=all(x['passed'] for x in checks),decision='PASS_FIXED_BASELINE_CASE' if all(x['passed'] for x in checks) else 'LIMITATIONS_REMAIN',
        settling=dict(final_window_complete=bool(finalcomplete),final_samples=int(final.sum()),final2s={k:w.quickstats(x) for k,x in finalvalues.items() if len(x)},position_speed_balance_passed=stop,total_angular_rotation_passed=spin,required_settling_passed=stop and spin),
        target_interpretation='Raw current-state native target, analysis only' if raw_target else 'Actual used target')


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    files=[Path(__file__),HERE/'test_contracts.py',PRIOR,w.OLDMATH,w.ROUTE,DEFS,SETTINGS,I91DEFS,BASE/'feature/frozen_stage01/receipt.json']
    inputs=[OLDN,OLDG,XML,CONFIG,OLDPARAM]
    root=ET.parse(XML).getroot();fork=root.find(".//body[@name='fork']");mass=sum(float(x.attrib['mass']) for x in fork.iter('inertial'));upper=fork.find('inertial');cfg=json.loads(CONFIG.read_text());params=json.loads(OLDPARAM.read_text())['parameters']
    radius=cfg['geometry']['sphere_radius_m'];gravity=abs(cfg['simulation']['gravity_m_s2'][2]);uppermoment=float(upper.attrib['mass'])*float(upper.attrib['pos'].split()[2])
    constants=dict(weight_N=mass*gravity,radius_m=radius,gravity=gravity,lean_factor=mass*radius/uppermoment,lean_gain=params['lean_gain'],max_lean_deg=params['max_lean_deg'],support_feedforward=params['support_feedforward'])
    save(out/'registration.json',dict(iteration='I-99',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},old_inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},definitions=json.loads(DEFS.read_text()),constants=constants,new_physics_arrays_opened=False,scope='Independent prefix metrics and full12 performance gates for used/raw-current-native targets; full recovery-schema metadata is outside this verifier. Streaming normal/quaternion/support audit; no primary metric imports.'))
    for p in files:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)


def run(a):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    for name,b in {**reg['sources'],**reg['old_inputs']}.items():assert binding(ROOT/name)==b,name
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);paths={}
    for arm,outer in [('N',a.native.resolve()),('G',a.gap.resolve()),('H',a.candidate.resolve())]:
        inner=outer/'child/campaign/runs/eight_p090_N';paths[arm]=dict(precision=inner/'precision.npz',features=outer/'feature_rows.jsonl',summary=inner/'summary.json',substeps=outer/'substeps.npz',outcome=outer/'outcome.json')
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for g in paths.values() for p in g.values()}))
    data={k:v.load(g['precision']) for k,g in paths.items()};oldN=v.load(OLDN);oldG=v.load(OLDG)
    nparity={k:v.exact(data['N'][k],x) for k,x in oldN.items()};gparity={k:v.exact(data['G'][k],x) for k,x in oldG.items()};assert len(nparity)==len(gparity)==79 and all(nparity.values()) and all(gparity.values())
    spec=importlib.util.spec_from_file_location('i99_independent_route',w.ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('eight');line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    scores={};full_used={};full_raw={};full_complementary={};audits={};subaudits={};saved_masks={k:x['command_held_after_row'].copy() for k,x in data.items()}
    for arm,p in data.items():
        rawq,audit=stream(paths[arm]['features'],p,reg['constants']);audits[arm]=audit
        tiny=[dict(raw_native_reference_quat=q) for q in rawq];s=v.series(p,tiny,line,{k:x[:len(p['time_s'])] for k,x in data['N'].items()})
        np.testing.assert_array_equal(p['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(len(p['time_s']),1)))
        assert v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1]) and v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']))
        closure=sum(p[k] for k in COMPONENTS)-p['exact_applied'];assert np.max(abs(closure))<1e-11
        pfx=prefix(p);spfx={k:x[:9001].copy() for k,x in s.items()};scores[arm]=prefix_score(pfx,spfx,reg['definitions'])
        if arm in ['N','H']:
            summary=json.loads(paths[arm]['summary'].read_text());d91=json.loads(I91DEFS.read_text());full_used[arm]=strict(p,s,summary,d91);full_raw[arm]=strict(p,s,summary,d91,True)
            full_complementary[arm]={name:{key:v.stats(p['time_s'],s[key],v.mask(p['time_s'],lo,hi)) for key in ['native_up_error_deg','raw_native_up_error_deg','saved_native_up_error_deg']} for name,(lo,hi) in [('full',(0,133)),('final',(131,133))]}
        sub=v.load(paths[arm]['substeps']);indices=np.rint(sub['control_start_time_s']/.005).astype(int)
        assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][indices]);subaudits[arm]=dict(rows=len(sub['time_s']),actual_held_input_matches=True)
        assert np.array_equal(p['command_held_after_row'],saved_masks[arm])
    if len(data['H']['time_s'])<9001:
        report=dict(iteration='I-99',decision='ADVERSE_EARLY_H_STOP',initial_prefix_complete=False,
            full_route_used=full_used,full_route_raw_current_native=full_raw,feature_audits=audits,
            substep_audits=subaudits,no_automatic_adoption=True,
            qualification='Preserved partial recording; no completed45s gate or133s arrival claim.')
        save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});return
    comparisons={};d=reg['definitions']
    for arm in ['G','H']:
        old=v.gates('gap',scores['N'],scores[arm],d);outcome=json.loads(paths[arm]['outcome'].read_text());failure=outcome['physical_failure'];old.append(dict(name='no_physical_failure',actual=failure,limit=None,passed=failure is None))
        practical=[dict(x) for x in old];tiltrow=next(x for x in practical if x['name']=='absolute_tilt');tiltrow.update(limit=d['practical_absolute_tilt_cap_deg'],passed=tiltrow['actual']<=d['practical_absolute_tilt_cap_deg']+1e-12)
        comparisons[arm]=dict(original_I95_checks=old,practical_I99_checks=practical,original_I95_passed=all(x['passed'] for x in old),practical_I99_passed=all(x['passed'] for x in practical))
    first={}
    for pair in [('N','H'),('G','H')]:
        left,right=[prefix(data[k]) for k in pair];diff={k:v.firstdiff(left[k],right[k]) for k in left};idx=diff['exact_applied']
        if idx is not None:
            for key in v.PHYSICAL:assert v.exact(left[key][:idx+1],right[key][:idx+1]),(pair,key)
        first['_to_'.join(pair)]={key:None if i is None else float(left['time_s'][i]) for key,i in diff.items()}
    decision='INITIAL_PRACTICAL_PASS_REQUIRES_ROOT_REVIEW' if comparisons['H']['practical_I99_passed'] else 'INITIAL_PRACTICAL_CRITERIA_FAILED'
    report=dict(iteration='I-99',decision=decision,native_all79_parity=[dict(field=k,bit_exact=x) for k,x in nparity.items()],historical_G_all79_parity=[dict(field=k,bit_exact=x) for k,x in gparity.items()],prefix=scores,comparisons=comparisons,
        full_route_used=full_used,full_route_raw_current_native=full_raw,full_complementary_target_metrics=full_complementary,feature_audits=audits,substep_audits=subaudits,first_difference_s=first,raw_held_masks_preserved=True,
        prefix45_final_command_analysis_only_unheld=True,no_automatic_adoption=True)
    save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()})
    print(json.dumps(v.clean(dict(decision=decision,Hfailed=[x for x in comparisons['H']['practical_I99_checks'] if not x['passed']],full_used={k:x['decision'] for k,x in full_used.items()},full_raw={k:x['decision'] for k,x in full_raw.items()}))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register',action='store_true');p.add_argument('--native',type=Path);p.add_argument('--gap',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register:register()
    else:run(a)
