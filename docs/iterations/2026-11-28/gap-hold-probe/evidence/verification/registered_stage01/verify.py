"""Independent I94 held-rim-normal probe evaluation; no simulator/controller calls."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
OLD_BASE = ROOT/'results/baseline_trajectory_suite_20261128'
OLD = OLD_BASE/'campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'
SEAL = OLD_BASE/'campaign/outputs_sealed.json'
ROUTE = ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
DEFINITIONS = HERE/'definitions.json'
PHYSICAL_FIRST_COMMAND_FIELDS = ['exact_qpos', 'exact_qvel', 'exact_previous_applied',
                                'exact_nominal_joints_before', 'exact_observer_wrench',
                                'exact_observer_generalized', 'truth_patch_loads_N',
                                'truth_patch_points_m', 'truth_equivalent_point_m']


def binding(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''): h.update(block)
    return dict(bytes=Path(p).stat().st_size,sha256=h.hexdigest())


def clean(x):
    if isinstance(x,dict): return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)): return [clean(v) for v in x]
    if isinstance(x,np.ndarray): return clean(x.tolist())
    if isinstance(x,np.generic): return clean(x.item())
    if isinstance(x,float) and not np.isfinite(x): return None
    return x


def save(p,value):
    with Path(p).open('x') as f: json.dump(clean(value),f,indent=2,allow_nan=False); f.write('\n')


def arrays(p):
    with np.load(p,allow_pickle=False) as z: return {k:z[k].copy() for k in z.files}


def exact(a,b):
    return a.shape==b.shape and a.dtype==b.dtype and a.tobytes()==b.tobytes()


def first_diff(a,b):
    if a.shape!=b.shape or a.dtype!=b.dtype: return 0
    aa=np.ascontiguousarray(a).view(np.uint8).reshape(len(a),-1)
    bb=np.ascontiguousarray(b).view(np.uint8).reshape(len(b),-1)
    ids=np.flatnonzero(np.any(aa!=bb,axis=1))
    return int(ids[0]) if len(ids) else None


def time_mask(t,lo,hi,closed=True,tol=1e-8):
    t=np.asarray(t,float)
    return (t>=lo-tol)&((t<=hi+tol) if closed else (t<hi-tol))


def rotations(q):
    q=np.asarray(q,float).copy(); q/=np.linalg.norm(q,axis=1)[:,None]; w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)


def angle(a,b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))


def polyline_distance(points,line):
    start=line[:-1]; segment=np.diff(line,axis=0); den=np.sum(segment*segment,axis=1)
    assert np.all(den>0)
    out=[]
    for lo in range(0,len(points),64):
        delta=np.asarray(points)[lo:lo+64,None,:]-start[None,:,:]
        u=np.clip(np.sum(delta*segment,axis=2)/den,0.,1.)
        out.extend(np.sqrt(np.min(np.sum((delta-u[:,:,None]*segment)**2,axis=2),axis=1)))
    return np.asarray(out)


def series(p,reference,path):
    q,v=p['exact_qpos'],p['exact_qvel']; r=rotations(q[:,3:7]); up=r[:,:,2]
    own=rotations(p['exact_reference_quat'])[:,:,2]; saved=rotations(reference['exact_reference_quat'])[:,:,2]
    vertical=np.tile([0.,0.,1.],(len(q),1)); omega=np.einsum('nij,nj->ni',r,v[:,3:6])
    return dict(time_s=p['time_s'],xy=q[:,:2],xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),
                requested_speed_m_s=np.linalg.norm(p['exact_reference_velocity_m_s'],axis=1),
                timed_error_m=np.linalg.norm(q[:,:2]-p['exact_reference_xy'],axis=1),
                geometric_error_m=polyline_distance(q[:,:2],path),
                own_up_error_deg=angle(up,own),saved_native_up_error_deg=angle(up,saved),
                absolute_tilt_deg=angle(up,vertical),total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),
                world_z_angular_speed_abs_rad_s=abs(omega[:,2]),
                velocity_tracking_error_m_s=np.linalg.norm(v[:,:2]-p['exact_reference_velocity_m_s'],axis=1))


def stats(x):
    return dict(maximum=float(np.max(x)),rms=float(np.sqrt(np.mean(np.asarray(x)**2))),final=float(x[-1])) if len(x) else None


def spans(t,mask):
    changes=np.diff(np.r_[False,mask,False].astype(int)); starts=np.flatnonzero(changes==1); ends=np.flatnonzero(changes==-1)
    return [dict(start_s=float(t[a]),last_sample_s=float(t[b-1]),span_s=float(t[b-1]-t[a]),sample_count=int(b-a)) for a,b in zip(starts,ends)]


def metric(p,s,d,direction):
    t=p['time_s']; held=p['command_held_after_row'].astype(bool); dt=np.r_[np.diff(t),0.]
    speed=s['xy_speed_m_s']; desired=s['requested_speed_m_s']; lo,hi=d['intervention_window_s']
    low=time_mask(t,lo,hi,False)&(speed<d['low_motion_actual_speed_strictly_below_m_s'])&(desired>d['low_motion_desired_speed_strictly_above_m_s'])
    all_spans=spans(t,low); descriptive=[r for r in all_spans if r['span_s']>=d['low_motion_minimum_descriptive_span_s']-1e-8]
    clipped=abs(p['exact_requested'])>p['exact_input_bounds']+1e-12
    command_closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied']
    result=dict(actual_end_s=float(t[-1]),rows=len(t),low_motion_held_state_occupancy_s=float(dt[low&held].sum()),low_motion_all_spans=all_spans,low_motion_spans_at_least_0p5s=descriptive,
                no_full_route_acceptance_claim=True,windows={},progress={},
                command_identity=dict(previous_applied=exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1]),
                                      clipped_request=exact(np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']),p['exact_applied']),
                                      component_closure_max_abs=float(np.max(abs(command_closure)))))
    for name,(a,b) in d['metric_windows_s'].items():
        mask=time_mask(t,a,b); hm=time_mask(t,a,b,False)&held
        record={key:stats(value[mask]) for key,value in s.items() if key not in ['time_s','xy']}
        accmask=time_mask(t[10:],a,b)&time_mask(t[:-10],a,b)
        accel=np.linalg.norm(p['exact_qvel'][10:,:3]-p['exact_qvel'][:-10,:3],axis=1)/(t[10:]-t[:-10])
        record.update(acceleration_50ms_3D_m_s2=stats(accel[accmask]),clipped_any_held_s=float(dt[hm&clipped.any(axis=1)].sum()),clipped_each_held_s=np.sum(dt[hm,None]*clipped[hm],axis=0),applied_peak_abs=np.max(abs(p['exact_applied'][hm]),axis=0),requested_peak_abs=np.max(abs(p['exact_requested'][hm]),axis=0))
        result['windows'][name]=record
    start=int(np.argmin(abs(t-25.))); assert abs(t[start]-25.)<1e-8
    for at in [40.,45.]:
        i=int(np.argmin(abs(t-at))); assert abs(t[i]-at)<1e-8
        displacement=s['xy'][i]-s['xy'][start]
        result['progress'][str(at)]=dict(signed_projected_displacement_m=float(displacement@direction),displacement_xy_m=displacement,path_length_m=float(np.linalg.norm(np.diff(s['xy'][start:i+1],axis=0),axis=1).sum()),timed_error_m=float(s['timed_error_m'][i]),geometric_error_m=float(s['geometric_error_m'][i]))
    return result


def row_audit(path,p,policy,d):
    rows=[json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    assert len(rows)==len(p['time_s'])
    clock=np.array([r['time_s'] for r in rows]); assert np.all(abs(clock-p['time_s'])<1e-8)
    natural=np.array([r['native_hold_axis'] for r in rows],bool); passed=np.array([r['passed_hold_axis'] for r in rows],bool)
    requested=np.array([r['requested_velocity'] for r in rows],float)
    assert np.max(abs(requested-p['exact_reference_velocity_m_s']))<1e-12
    eligible=time_mask(clock,*d['intervention_window_s'],False)&natural&(np.linalg.norm(requested,axis=1)>d['requested_speed_for_suppression_m_s'])
    expected=eligible if policy=='release' else np.zeros(len(clock),bool)
    active=np.array([r['intervention_active'] for r in rows],bool)
    assert np.array_equal(active,expected)
    assert np.array_equal(passed,natural&~expected)
    after=np.array([r['normal_after'] for r in rows],float)
    assert np.max(abs(after-p['exact_estimated_normal']))<1e-12
    return dict(rows=len(rows),native_hold_rows=int(natural.sum()),eligible_rows=int(eligible.sum()),suppressed_rows=int(active.sum()),first_suppressed_s=float(clock[np.flatnonzero(active)[0]]) if active.any() else None),active


def substep_audit(path,p):
    z=arrays(path); t=z['time_s']; starts=z['control_start_time_s']; indices=np.rint(starts/.005).astype(int)
    assert len(t)==12500 and abs(t[0]-27.501)<1e-8 and abs(t[-1]-40.)<1e-8
    assert np.all(z['hold_completed']) and np.all(abs(np.diff(t)-.001)<1e-8)
    assert np.array_equal(z['held_input'],p['exact_applied'][indices])
    return dict(samples=len(t),first_time_s=float(t[0]),last_time_s=float(t[-1]),all_holds_completed=True,held_input_matches_emitted_precision_command=True)


def register():
    out=HERE/'registered_stage01'; out.mkdir(parents=True,exist_ok=False)
    sealed=json.loads(SEAL.read_text()); assert binding(OLD)==sealed['files'][str(OLD.relative_to(OLD_BASE))]
    source={str(p.relative_to(ROOT)):binding(p) for p in [Path(__file__),DEFINITIONS,HERE/'test_contracts.py',ROUTE]}
    save(out/'registration.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),source=source,
         existing_inputs={str(p.relative_to(ROOT)):binding(p) for p in [OLD,SEAL]},definitions=json.loads(DEFINITIONS.read_text()),
         new_physics_arrays_opened=False,scope='Evaluator and metric definitions registered before new native/candidate outcomes; no outcome-based performance gate.'))
    for p in [Path(__file__),DEFINITIONS,HERE/'test_contracts.py']: shutil.copyfile(p,out/p.name)
    print(json.dumps(dict(registration=str(out/'registration.json'),**binding(out/'registration.json'))))


def verify_registration():
    reg=json.loads((HERE/'registered_stage01/registration.json').read_text())
    for p,v in {**reg['source'],**reg['existing_inputs']}.items(): assert binding(ROOT/p)==v,p
    return reg


def run(args):
    reg=verify_registration(); d=reg['definitions']; out=HERE/'completed_stage01'; out.mkdir(exist_ok=False)
    paths={name:BASE/'campaign'/stage for name,stage in [('native','native45_stage01'),('release','release45_stage01')]}
    files={name:dict(precision=p/'child/campaign/runs/eight_p090_N/precision.npz',audit=p/'hold_rows.jsonl',substeps=p/'substeps.npz') for name,p in paths.items()}
    save(out/'registered_before_arrays.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),registration_sha256=binding(HERE/'registered_stage01/registration.json')['sha256'],inputs={str(p.relative_to(ROOT)):binding(p) for group in files.values() for p in group.values()}))
    old=arrays(OLD); data={name:arrays(group['precision']) for name,group in files.items()}
    report=dict(iteration='I-94',scope=d['scope'],native_parity={},candidate_prefix={},audit={},substep_audit={},metrics={},paired_deltas={})
    for name,p in data.items():
        assert len(p['time_s'])==d['expected_rows'] and abs(p['time_s'][-1]-d['duration_s'])<1e-8
        assert np.all(abs(np.diff(p['time_s'])-d['control_dt_s'])<1e-8)
        assert np.array_equal(p['time_s'],old['time_s'][:len(p['time_s'])])
        assert not p['command_held_after_row'][-1] and np.all(p['command_held_after_row'][:-1])
        report['audit'][name],active=row_audit(files[name]['audit'],p,name,d)
        report['substep_audit'][name]=substep_audit(files[name]['substeps'],p)
    n=data['native']; c=data['release']; size=len(n['time_s']); prefix={k:v[:size].copy() for k,v in old.items()}
    prefix['command_held_after_row'][-1]=False
    report['native_parity']={k:exact(n[k],v) for k,v in prefix.items()}
    assert len(prefix)==79 and all(report['native_parity'].values())
    differences={k:first_diff(n[k],c[k]) for k in prefix}; first_any=min(v for v in differences.values() if v is not None)
    first_command=differences['exact_applied']; first_normal=differences['exact_estimated_normal']
    assert first_command is not None and first_normal is not None
    _,active=row_audit(files['release']['audit'],c,'release',d)
    assert active[first_normal] and n['time_s'][first_any]>=25.-1e-8
    for key in PHYSICAL_FIRST_COMMAND_FIELDS: assert exact(n[key][:first_command+1],c[key][:first_command+1]),key
    for key,j in differences.items():
        assert exact(n[key][:first_any],c[key][:first_any]),key
    report['candidate_prefix']=dict(first_difference_per_field_s={k:float(n['time_s'][v]) if v is not None else None for k,v in differences.items()},first_any_difference_s=float(n['time_s'][first_any]),first_changed_command_s=float(n['time_s'][first_command]),first_changed_normal_s=float(n['time_s'][first_normal]),all_fields_prefix_exact=True,physical_and_observer_inputs_exact_through_first_changed_command=True)
    spec=importlib.util.spec_from_file_location('_i94_reference_geometry',ROUTE); route_module=importlib.util.module_from_spec(spec); spec.loader.exec_module(route_module)
    route=route_module.make_route('eight'); line=route.origin+np.array([route.rotation@route.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    i=int(np.argmin(abs(n['time_s']-25.))); direction=n['exact_reference_velocity_m_s'][i]; direction=direction/np.linalg.norm(direction)
    signals={}
    for name,p in data.items():
        signals[name]=series(p,prefix,line); report['metrics'][name]=metric(p,signals[name],d,direction)
        assert all(report['metrics'][name]['command_identity'][k] for k in ['previous_applied','clipped_request'])
        assert report['metrics'][name]['command_identity']['component_closure_max_abs']<1e-12
    report['fixed_progress_direction_world_XY']=direction
    report['paired_deltas']['low_motion_held_state_occupancy_s']=report['metrics']['release']['low_motion_held_state_occupancy_s']-report['metrics']['native']['low_motion_held_state_occupancy_s']
    for at in ['40.0','45.0']:
        report['paired_deltas']['projected_progress_'+at+'_m']=report['metrics']['release']['progress'][at]['signed_projected_displacement_m']-report['metrics']['native']['progress'][at]['signed_projected_displacement_m']
    report['valid_causal_evidence']=True; report['full_route_acceptance_assessed']=False
    report['interpretation_limit']='This estimates the effect of one precisely bounded estimator-hold intervention. It does not prove the entire stall force cause, solve other deviations, validate a sensor or qualify a full controller.'
    save(out/'report.json',report)
    np.savez_compressed(out/'signals.npz',**{name+'__'+key:value for name,s in signals.items() for key,value in s.items()})
    verify_registration(); save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(clean(dict(output=str(out),candidate_prefix=report['candidate_prefix'],paired_deltas=report['paired_deltas'])),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--register',action='store_true'); parser.add_argument('--run',action='store_true'); args=parser.parse_args()
    if args.register: register()
    if args.run: run(args)
