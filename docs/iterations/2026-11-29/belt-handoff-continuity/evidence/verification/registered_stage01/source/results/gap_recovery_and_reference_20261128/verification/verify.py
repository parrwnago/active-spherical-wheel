"""Independent I95 measurements, feature scope and paired gates.

Uses original analytic route geometry, never primary metric implementations,
controller updates, simulation integration or contact queries.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
DEFS=BASE/'evaluation/definitions.json';I91=ROOT/'results/baseline_trajectory_suite_20261128'
I91DEFS=I91/'evaluation/definitions.json';ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
PHYSICAL=['exact_qpos','exact_qvel','exact_previous_applied','exact_nominal_joints_before',
          'exact_observer_wrench','exact_observer_generalized','truth_patch_loads_N','truth_patch_points_m','truth_equivalent_point_m']


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
    if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    return x
def save(p,x):
    with p.open('x') as f:json.dump(clean(x),f,indent=2,allow_nan=False);f.write('\n')
def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def exact(a,b):return a.shape==b.shape and a.dtype==b.dtype and a.tobytes()==b.tobytes()
def firstdiff(a,b):
    aa=np.ascontiguousarray(a).view(np.uint8).reshape(len(a),-1);bb=np.ascontiguousarray(b).view(np.uint8).reshape(len(b),-1)
    ids=np.flatnonzero(np.any(aa!=bb,axis=1));return int(ids[0]) if len(ids) else None
def mask(t,a,b,closed=True):return (t>=a-1e-8)&((t<=b+1e-8) if closed else (t<b-1e-8))
def rotations(q):
    q=np.asarray(q,float).copy();q/=np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)
def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))
def polyline(points,line):
    origin=line[:-1];edge=np.diff(line,axis=0);norm=np.sum(edge*edge,axis=1);out=[]
    assert np.all(norm>0)
    for first in range(0,len(points),64):
        r=points[first:first+64,None,:]-origin[None,:,:]
        u=np.clip(np.sum(r*edge,axis=2)/norm,0,1)
        out.extend(np.sqrt(np.min(np.sum((r-u[:,:,None]*edge)**2,axis=2),axis=1)))
    return np.asarray(out)
def spans(t,m):
    change=np.diff(np.r_[False,m,False].astype(int));a=np.flatnonzero(change==1);b=np.flatnonzero(change==-1)
    return [dict(start_s=t[x],last_sample_s=t[y-1],span_s=t[y-1]-t[x],sample_count=int(y-x)) for x,y in zip(a,b)]
def stats(t,x,m):
    ids=np.flatnonzero(m&np.isfinite(x));v=x[ids]
    if not len(v):return None
    j=int(np.argmax(v));return dict(maximum=float(v[j]),rms=float(np.sqrt(np.mean(v*v))),peak_time_s=float(t[ids[j]]))


def series(p,features,line,native):
    t=p['time_s'];q=p['exact_qpos'];v=p['exact_qvel'];R=rotations(q[:,3:7]);up=R[:,:,2]
    own=rotations(p['exact_reference_quat'])[:,:,2]
    raw=rotations(np.array([r['raw_native_reference_quat'] for r in features]))[:,:,2]
    saved=rotations(native['exact_reference_quat'])[:,:,2];omega=np.einsum('nij,nj->ni',R,v[:,3:6])
    acc=np.full(len(t),np.nan);acc[10:]=np.linalg.norm(v[10:,:3]-v[:-10,:3],axis=1)/.05
    return dict(time_s=t,xy=q[:,:2],timed_error_m=np.linalg.norm(q[:,:2]-p['exact_reference_xy'],axis=1),
        geometric_error_m=polyline(q[:,:2],line),goal_distance_m=np.linalg.norm(q[:,:2]-line[-1],axis=1),
        xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),timed_velocity_residual_m_s=np.linalg.norm(v[:,:2]-p['exact_reference_velocity_m_s'],axis=1),
        native_up_error_deg=angle(up,own),raw_native_up_error_deg=angle(up,raw),saved_native_up_error_deg=angle(up,saved),
        absolute_tilt_deg=angle(up,np.tile([0.,0.,1.],(len(t),1))),total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),
        world_z_speed_abs_rad_s=abs(omega[:,2]),acceleration_50ms_3d_m_s2=acc,
        desired_speed_m_s=np.linalg.norm(p['exact_reference_velocity_m_s'],axis=1))


def strict_straight(p,s,summary,d):
    t=p['time_s'];moving=mask(t,3.,35.,False);full=mask(t,0,45);tail=mask(t,43,45)
    value=dict(moving_geometric_rms_m=stats(t,s['geometric_error_m'],moving)['rms'],moving_geometric_peak_m=stats(t,s['geometric_error_m'],moving)['maximum'],
        moving_timed_rms_m=stats(t,s['timed_error_m'],moving)['rms'],full_timed_peak_m=stats(t,s['timed_error_m'],full)['maximum'],
        native_up_peak_deg=stats(t,s['native_up_error_deg'],full)['maximum'],native_up_rms_deg=stats(t,s['native_up_error_deg'],full)['rms'],
        absolute_tilt_peak_deg=stats(t,s['absolute_tilt_deg'],full)['maximum'],planar_speed_peak_m_s=stats(t,s['xy_speed_m_s'],full)['maximum'],
        acceleration_50ms_3d_peak_m_s2=stats(t,s['acceleration_50ms_3d_m_s2'],full)['maximum'])
    complete=len(t)==9001 and abs(t[-1]-45)<1e-8 and summary.get('completed') and summary.get('failure') is None
    checks=[dict(name='complete_no_physical_failure',actual=bool(complete),limit=True,passed=bool(complete))]
    for key,limit in d['practical_screen'].items():checks.append(dict(name=key,actual=value[key],limit=limit,passed=value[key]<=limit+1e-12))
    cfg=d['settling'];pose=(s['goal_distance_m']<=cfg['goal_distance_m']+1e-12)&(s['xy_speed_m_s']<=cfg['xy_speed_m_s']+1e-12)&(s['native_up_error_deg']<=cfg['native_up_error_deg']+1e-12)&(s['absolute_tilt_deg']<=cfg['absolute_tilt_deg']+1e-12)
    settling=bool(tail.sum()==401 and np.all(pose[tail]));rotation=bool(tail.sum()==401 and np.all(s['total_angular_speed_rad_s'][tail]<=cfg['total_angular_speed_rad_s']+1e-12))
    checks.extend([dict(name='final2s_position_speed_balance',actual=settling,limit=True,passed=settling),dict(name='final2s_full_platform_rotation',actual=rotation,limit=True,passed=rotation)])
    return dict(performance_checks=checks,performance_passed=all(r['passed'] for r in checks),decision='PASS_FIXED_BASELINE_CASE' if all(r['passed'] for r in checks) else 'LIMITATIONS_REMAIN')


def summarize(p,features,s,kind,d,summary,d91):
    t=p['time_s'];cfg=d[kind];windows=dict(whole=[0,45],local=cfg['local_window_s']);windows.update(followup=cfg['followup_window_s']) if kind=='gap' else windows.update(tail=cfg['tail_window_s'])
    result=dict(windows={},end={k:float(v[-1]) for k,v in s.items() if v.ndim==1},goal_and_settling_evaluated=kind=='reference')
    for name,(a,b) in windows.items():
        result['windows'][name]={k:stats(t,v,mask(t,a,b)&(t>=a+.05-1e-8 if k=='acceleration_50ms_3d_m_s2' else True)) for k,v in s.items() if k not in ['time_s','xy']}
    held=p['command_held_after_row'];dt=np.r_[np.diff(t),0.];clipped=np.any(abs(p['exact_requested'])>p['exact_input_bounds']+1e-12,axis=1)
    closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied']
    assert exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
    assert exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']))
    assert np.max(abs(closure))<1e-11
    result['commands']=dict(own=dict(clipped_any_seconds=float(dt[held&clipped].sum())),component_closure_max_abs=float(np.max(abs(closure))))
    if kind=='gap':
        low=mask(t,*cfg['local_window_s'],False)&(s['xy_speed_m_s']<cfg['low_actual_speed_m_s'])&(s['desired_speed_m_s']>cfg['high_desired_speed_m_s'])
        runs=spans(t,low);result.update(low_motion_spans=runs,longest_stall_s=max([r['span_s'] for r in runs],default=0.),low_motion_exposure_s=float(dt[low].sum()))
    else:result['I91_strict_full_route']=strict_straight(p,s,summary,d91)
    return result


def gates(kind,n,c,d):
    cfg=d[kind];shared=d['shared_safety'];rows=[]
    def add(name,value,limit):rows.append(dict(name=name,actual=value,limit=limit,passed=bool(value<=limit+1e-12)))
    high=lambda arm,w,k:arm['windows'][w][k]['maximum']
    if kind=='gap':
        add('gap_stall',c['longest_stall_s'],cfg['maximum_longest_sampled_stall_s'])
        add('local_timed_peak',high(c,'local','timed_error_m'),cfg['local_timed_peak_fraction_of_native']*high(n,'local','timed_error_m'))
        add('whole_geometric_peak',high(c,'whole','geometric_error_m'),high(n,'whole','geometric_error_m')+cfg['whole_geometric_peak_allowance_m'])
        add('absolute_tilt',high(c,'whole','absolute_tilt_deg'),min(cfg['absolute_tilt_cap_deg'],high(n,'whole','absolute_tilt_deg')+cfg['absolute_tilt_allowance_deg']))
        add('45s_timed_error',c['end']['timed_error_m'],n['end']['timed_error_m']+cfg['endpoint_timed_error_allowance_m'])
    else:
        add('local_geometric_peak',high(c,'local','geometric_error_m'),cfg['local_geometric_peak_fraction_of_native']*high(n,'local','geometric_error_m'))
        for key in ['timed_error_m','geometric_error_m']:add('whole_'+key+'_peak',high(c,'whole',key),high(n,'whole',key)+cfg['whole_timed_and_geometric_peak_allowance_m'])
        add('absolute_tilt',high(c,'whole','absolute_tilt_deg'),high(n,'whole','absolute_tilt_deg')+cfg['absolute_tilt_allowance_deg'])
        add('raw_native_up',high(c,'whole','raw_native_up_error_deg'),high(n,'whole','raw_native_up_error_deg')+cfg['raw_native_up_allowance_deg'])
        for key,allow in [('goal_distance_m','tail_goal_distance_allowance_m'),('xy_speed_m_s','tail_xy_speed_allowance_m_s'),('raw_native_up_error_deg','tail_native_up_allowance_deg'),('absolute_tilt_deg','tail_absolute_tilt_allowance_deg'),('total_angular_speed_rad_s','tail_total_angular_allowance_deg_s')]:
            tolerance=cfg[allow]*(np.pi/180 if allow.endswith('deg_s') else 1.)
            add('tail_'+key,high(c,'tail',key),high(n,'tail',key)+tolerance)
        before={r['name']:r['passed'] for r in n['I91_strict_full_route']['performance_checks']};after={r['name']:r['passed'] for r in c['I91_strict_full_route']['performance_checks']}
        new=[key for key,v in before.items() if v and not after[key]];rows.append(dict(name='no_new_I91_strict_failure',actual=new,limit=[],passed=not new))
    for key in ['timed_error_m','geometric_error_m']:add('whole_'+key+'_rms',c['windows']['whole'][key]['rms'],cfg['whole_rms_factor']*n['windows']['whole'][key]['rms']+cfg['whole_rms_allowance_m'])
    a=high(n,'whole','acceleration_50ms_3d_m_s2');add('whole_acceleration',high(c,'whole','acceleration_50ms_3d_m_s2'),max(shared['acceleration_factor']*a,a+shared['acceleration_absolute_allowance_m_s2']))
    w=high(n,'whole','total_angular_speed_rad_s');add('whole_total_angular_speed',high(c,'whole','total_angular_speed_rad_s'),max(shared['total_angular_factor']*w,w+np.radians(shared['total_angular_absolute_allowance_deg_s'])))
    add('clipped_exposure',c['commands']['own']['clipped_any_seconds'],n['commands']['own']['clipped_any_seconds']+shared['clipping_exposure_allowance_s'])
    return rows


def feature_scope(p,rows,kind):
    assert len(rows)==len(p['time_s'])
    assert np.max(abs(np.array([r['time_s'] for r in rows])-p['time_s']))<1e-8
    variant=rows[0]['variant'];changed=[]
    for i,row in enumerate(rows):
        assert row['estimator']['native_hold_axis']==row['estimator']['passed_hold_axis']
        assert np.max(abs(np.asarray(row['estimator']['normal_after'])-p['exact_estimated_normal'][i]))<1e-12
        if variant=='N':assert row['native_original_boundary_verified'];continue
        assert row['candidate_declared_boundary_verified'];f=row['feature']
        if kind=='reference':
            raw=np.asarray(f['native_joint_reference_rad_s']);used=np.asarray(f['used_joint_reference_rad_s']);B=p['exact_feedback_gain'][i,:,15:18]
            np.testing.assert_allclose(used,f['scale']*raw,rtol=0,atol=1e-12)
            np.testing.assert_array_equal(used,p['exact_feedback_reference_qvel'][i,6:9]);np.testing.assert_array_equal(raw,p['exact_allocation_drive_reference'][i,:3])
            presync=sum(p[k][i] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
            np.testing.assert_allclose(presync,np.asarray(f['zero_joint_reference_command'])+B@used,rtol=0,atol=1e-11)
            np.testing.assert_allclose(p['exact_error'][i,15:18],p['exact_qvel'][i,6:9]-used,rtol=0,atol=1e-12)
            np.testing.assert_array_equal(p['exact_reference_quat'][i],row['raw_native_reference_quat'])
            if f['feasible_scalar_exists']:assert np.all(abs(presync)<=p['exact_input_bounds'][i]+1e-11)
            changed.append(not np.array_equal(raw,used))
        else:
            offset=np.asarray(f['offset_rad']);delivered=np.asarray(f['delivered_offset_rad']);native=np.asarray(f['native_reference_quat'])
            assert np.linalg.norm(offset)<=np.radians(2.5)+1e-12
            np.testing.assert_allclose(delivered,float(f['geometric_projection_scale'])*offset,atol=1e-12,rtol=0)
            vector=np.r_[-delivered[1],delivered[0],0.];theta=np.linalg.norm(vector)
            r=np.r_[np.cos(theta/2),vector*np.sin(theta/2)/theta] if theta else np.array([1.,0.,0.,0.])
            w,v=r[0],r[1:];x,u=native[0],native[1:];expected=np.r_[w*x-v@u,w*u+x*v+np.cross(v,u)]
            np.testing.assert_allclose(p['exact_reference_quat'][i],expected,atol=1e-11,rtol=0)
            np.testing.assert_array_equal(native,row['raw_native_reference_quat'])
            np.testing.assert_array_equal(f['native_vref'],p['exact_reference_qvel'][i])
            assert f['estimator_normal_unchanged'] and f['rolling_feedforward_unchanged']
            assert np.linalg.norm(f['offset_rate_rad_s'])<=np.radians(.8)+1e-10
            changed.append(bool(np.any(offset)))
    return dict(variant=variant,rows=len(rows),feature_changed_rows=int(np.sum(changed)),all_scope_checks_passed=True)


def register():
    out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False)
    sources=[Path(__file__),DEFS,I91DEFS,ROUTE,HERE/'test_contracts.py']
    inputs=[I91/'campaign/outputs_sealed.json']+[I91/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz' for case in ['straight_m100_N','eight_p090_N']]
    save(out/'registration.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in sources},existing_inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},definitions=json.loads(DEFS.read_text()),new_physics_arrays_opened=False,scope='Independent direct formula evaluation; shared prospective numericdefinitions only, no primary metric code imported.'))
    for p in sources:target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)


def run(args):
    reg=json.loads((HERE/'registered_stage01/registration.json').read_text())
    for name,v in {**reg['sources'],**reg['existing_inputs']}.items():assert binding(ROOT/name)==v,name
    d=reg['definitions'];d91=json.loads(I91DEFS.read_text());kind=args.feature;case='straight_m100_N' if kind=='reference' else 'eight_p090_N';route='straight' if kind=='reference' else 'eight'
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    paths={label:outer.resolve() for label,outer in [('native',args.native),('candidate',args.candidate)]}
    files={label:dict(precision=outer/'child/campaign/runs'/case/'precision.npz',feature=outer/'feature_rows.jsonl',summary=outer/'child/campaign/runs'/case/'summary.json',outcome=outer/'outcome.json',substeps=outer/'substeps.npz') for label,outer in paths.items()}
    save(out/'registered_before_arrays.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),registration=binding(HERE/'registered_stage01/registration.json'),inputs={str(p.relative_to(ROOT)):binding(p) for group in files.values() for p in group.values()}))
    old=load(I91/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz');data={label:load(g['precision']) for label,g in files.items()};t=data['native']['time_s']
    assert len(t)==9001 and np.array_equal(t,data['candidate']['time_s']) and np.max(abs(np.diff(t)-.005))<1e-8
    expected={k:v[:9001].copy() for k,v in old.items()};expected['command_held_after_row'][-1]=False
    parity={k:exact(data['native'][k],v) for k,v in expected.items()};assert len(parity)==79 and all(parity.values())
    diffs={k:firstdiff(data['native'][k],data['candidate'][k]) for k in expected}
    changed=[v for v in diffs.values() if v is not None];first=min(changed) if changed else None;firstcmd=diffs['exact_applied']
    if firstcmd is not None:
        for k in PHYSICAL:assert exact(data['native'][k][:firstcmd+1],data['candidate'][k][:firstcmd+1]),k
    if first is not None:
        for k in expected:assert exact(data['native'][k][:first],data['candidate'][k][:first]),k
    spec=importlib.util.spec_from_file_location('_i95_independent_route',ROUTE);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);r=m.make_route(route)
    line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    report=dict(iteration='I-95',feature=kind,native_parity=parity,feature_audits={},substep_audits={},native=None,candidate=None,
        first_difference_s={k:None if v is None else float(t[v]) for k,v in diffs.items()},all_fields_prefix_exact=True,physical_observer_prefix_through_first_changed_command=True)
    signals={}
    for label,p in data.items():
        features=[json.loads(line) for line in files[label]['feature'].read_text().splitlines()]
        report['feature_audits'][label]=feature_scope(p,features,kind)
        assert np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['native_observer_update_count']==1)
        sub=load(files[label]['substeps']);indices=np.rint(sub['control_start_time_s']/.005).astype(int)
        assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][indices])
        report['substep_audits'][label]=dict(rows=len(sub['time_s']),held_input_matches=True)
        signals[label]=series(p,features,line,data['native'])
        summary=json.loads(files[label]['summary'].read_text());report[label]=summarize(p,features,signals[label],kind,d,summary,d91)
    checks=gates(kind,report['native'],report['candidate'],d);failure=json.loads(files['candidate']['outcome'].read_text())['physical_failure']
    checks.append(dict(name='no_physical_failure',actual=failure,limit=None,passed=failure is None))
    passed=all(row['passed'] for row in checks);report.update(checks=checks,paired_initial_gate_passed=passed,
        decision='ELIGIBLE_FOR_REGISTERED_BROADER_REGRESSION' if passed else 'STOP_FEATURE_INITIAL_REGRESSION',default_adoption=False,combination_tested=False)
    save(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{label+'__'+key:v for label,s in signals.items() for key,v in s.items()})
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(clean(dict(feature=kind,decision=report['decision'],failed=[r for r in checks if not r['passed']]))))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--feature',choices=['gap','reference']);ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);args=ap.parse_args()
    if args.register:register()
    else:
        if not(args.feature and args.native and args.candidate and args.output):raise ValueError('Feature and both completed outer paths plus output required')
        run(args)
