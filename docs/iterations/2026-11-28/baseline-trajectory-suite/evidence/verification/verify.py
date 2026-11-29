"""Independent I91 fixed-baseline trajectory audit; no plant/controller calls."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
HERE=Path(__file__).resolve().parent
REGISTRATION_STAGE='registered_stage02'
ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
HISTORICAL=ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz'
PHASES={'m100':-1.,'p030':.3,'p090':.9}
DURATIONS={'straight':45.,'arc':45.,'eight':133.}
BOUNDS=np.array([1.5,.6,.6,.6,.6])


def binding(p):
    p=Path(p);h=hashlib.sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x)for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [clean(x)for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float)and not np.isfinite(v):return None
    return v


def save(p,v):
    with Path(p).open('x')as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def module(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m


def case_ids():return [f'{route}_{phase}_N'for route in DURATIONS for phase in PHASES]


def paths(runs,case):
    outer=runs/case;inner=outer/'child/campaign/runs'/case
    return dict(outer=outer,inner=inner,precision=inner/'precision.npz',rollout=inner/'rollout.npz',summary=inner/'summary.json',provenance=inner/'provenance.json',outcome=outer/'outcome.json',capacity=outer/'capacity_receipt.json')


def design_bounds_valid(receipt):return bool(np.array_equal(receipt['design_bounds'],[1.5,.6,.6,.3,.3]))


def exact(a,b):return a.shape==b.shape and a.dtype==b.dtype and a.tobytes()==b.tobytes()


def rotations(q):
    q=np.asarray(q,float).copy();q/=np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]).transpose(2,0,1)


def angles(a,b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.einsum('ni,ni->n',a,b)))


def polyline_distance(points,line,chunk=64):
    points=np.asarray(points,float);line=np.asarray(line,float);a=line[:-1];v=np.diff(line,axis=0);den=np.einsum('ij,ij->i',v,v)
    if np.any(den<=0):raise ValueError('Nondegenerate fixed polyline segments required')
    result=np.empty(len(points))
    for lo in range(0,len(points),chunk):
        delta=points[lo:lo+chunk,None,:]-a[None,:,:]
        alpha=np.clip(np.einsum('nki,ki->nk',delta,v)/den,0,1)
        residual=delta-alpha[:,:,None]*v
        result[lo:lo+chunk]=np.sqrt(np.min(np.einsum('nki,nki->nk',residual,residual),axis=1))
    return result


def maximum(a):return float(np.max(a))if len(a)else None

def rms(a):return float(np.sqrt(np.mean(np.asarray(a)**2)))if len(a)else None


def metrics(p,route,end):
    t=p['time_s'];q=p['exact_qpos'];v=p['exact_qvel'];n=len(t)
    R=rotations(q[:,3:7]);ref=rotations(p['exact_reference_quat']);up=R[:,:,2]
    refup=ref[:,:,2];vertical=np.tile([0.,0.,1.],(n,1))
    nativeup=angles(up,refup);tilt=angles(up,vertical)
    worldomega=np.einsum('nij,nj->ni',R,v[:,3:6]);total=np.linalg.norm(v[:,3:6],axis=1)
    speed=np.linalg.norm(v[:,:2],axis=1);timed=np.linalg.norm(q[:,:2]-p['exact_reference_xy'],axis=1)
    path=module(ROUTE,'_i91_independent_routes').make_route(route)
    line=path.origin+np.array([path.rotation@path.shape_derivatives(u)[0]for u in np.linspace(0,1,4097)])
    geo=polyline_distance(q[:,:2],line)
    move=(t>=path.start_s-1e-9)&(t<path.start_s+path.duration_s-1e-9)
    tail=(t>=end-2.-1e-9)&(t<=end+1e-9);tailcomplete=bool(abs(float(t[-1])-end)<=1e-8 and tail.sum()==401)
    goal=path(path.start_s+path.duration_s)[0];goalerror=np.linalg.norm(q[:,:2]-goal,axis=1)
    accel=np.linalg.norm(v[10:,:3]-v[:-10,:3],axis=1)/(t[10:]-t[:-10])if n>10 else np.array([])
    clipped=np.any(abs(p['exact_requested'])>p['exact_input_bounds']+1e-12,axis=1)
    held=p['command_held_after_row'].astype(bool);dt=np.r_[np.diff(t),0.]
    out=dict(actual_end_s=float(t[-1]),recorded_rows=n,terminal_window_complete=tailcomplete,
        moving_geometric_rms_m=rms(geo[move]),moving_geometric_peak_m=maximum(geo[move]),
        moving_timed_rms_m=rms(timed[move]),full_timed_peak_m=maximum(timed),
        full_native_up_peak_deg=maximum(nativeup),full_native_up_rms_deg=rms(nativeup),
        full_absolute_tilt_peak_deg=maximum(tilt),full_xy_speed_peak_m_s=maximum(speed),
        full_50ms_accel_peak_m_s2=maximum(accel),final_goal_error_m=float(goalerror[-1]),
        terminal_goal_peak_m=maximum(goalerror[tail]),terminal_xy_speed_peak_m_s=maximum(speed[tail]),
        terminal_native_up_peak_deg=maximum(nativeup[tail]),terminal_absolute_tilt_peak_deg=maximum(tilt[tail]),
        terminal_total_angular_speed_peak_rad_s=maximum(total[tail]),terminal_world_z_spin_peak_rad_s=maximum(abs(worldomega[tail,2])),
        full_total_angular_speed_peak_rad_s=maximum(total),full_world_z_spin_peak_rad_s=maximum(abs(worldomega[:,2])),
        clipped_held_duration_s=float(dt[held&clipped].sum()),clipped_held_fraction=float(dt[held&clipped].sum()/dt[held].sum())if dt[held].sum()>0 else None)
    return out


def screens(m,complete,finite,integrity,defs):
    limits=defs['limits'];tests={name:bool(m.get(name)is not None and m[name]<=limit+1e-12)for name,limit in limits.items()}
    tests.update(completed=bool(complete),finite=bool(finite),integrity=bool(integrity),terminal_window_complete=bool(m['terminal_window_complete']))
    hist=bool(m['terminal_window_complete']and m['terminal_goal_peak_m']<=.02 and m['terminal_xy_speed_peak_m_s']<=.02 and m['terminal_native_up_peak_deg']<=2 and m['terminal_world_z_spin_peak_rad_s']<=.05)
    return dict(gates=tests,passed=all(tests.values()),historical_world_z_four_condition_settling=hist)


def sources():
    files=[Path(__file__),HERE/'test_verify.py',HERE/'definitions.json',ROUTE]
    return {str(p.relative_to(ROOT)):binding(p)['sha256']for p in files}


def register():
    out=HERE/REGISTRATION_STAGE;out.mkdir(exist_ok=False)
    save(out/'registration.json',dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),source_sha256=sources(),input_bindings={str(HISTORICAL.relative_to(ROOT)):binding(HISTORICAL)},new_case_arrays_opened=False))
    for name in ['verify.py','test_verify.py','definitions.json']:shutil.copyfile(HERE/name,out/name)
    print(json.dumps(dict(registration=str(out/'registration.json'),**binding(out/'registration.json'))))


def verify(args):
    reg=json.loads((HERE/REGISTRATION_STAGE/'registration.json').read_text());assert reg['source_sha256']==sources()
    defs=json.loads((HERE/'definitions.json').read_text());seal=json.loads(args.seal.read_text());base=ROOT/seal['relative_base']
    assert seal['iteration']=='I-91'
    for name,b in reg['input_bindings'].items():assert binding(ROOT/name)==b,name
    inputs=[args.seal,HISTORICAL,ROUTE];casepaths={case:paths(args.runs,case)for case in case_ids()}
    for p in casepaths.values():
        for name in ['precision','rollout','summary','provenance','outcome','capacity']:
            target=p[name];assert binding(target)==seal['files'][str(target.relative_to(base))],target;inputs.append(target)
    out=args.output;out.mkdir(parents=True,exist_ok=False)
    save(out/'registered_before_arrays.json',dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),sources=sources(),inputs={str(p.relative_to(ROOT)):binding(p)for p in inputs},scope='Independent saved-array arithmetic and guards; no controller or physics.'))
    with np.load(HISTORICAL,allow_pickle=False)as z:historical={k:z[k].copy()for k in z.files}
    results={};lead={};banks={}
    for case,p in casepaths.items():
        with np.load(p['precision'],allow_pickle=False)as z:data={k:z[k].copy()for k in z.files}
        route,phase,_=case.split('_');end=DURATIONS[route];n=len(data['time_s'])
        assert len(data)==79 and n>0
        summary=json.loads(p['summary'].read_text());outcome=json.loads(p['outcome'].read_text());cap=json.loads(p['capacity'].read_text());prov=json.loads(p['provenance'].read_text())
        finite=bool(all(np.isfinite(data[k]).all()for k in ['time_s','exact_qpos','exact_qvel','exact_requested','exact_applied']))
        ledger=-np.einsum('nij,nj->ni',data['exact_feedback_gain'],data['exact_error'])
        request=sum(data[k]for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
        guards=dict(unit_quaternions=bool(np.all(abs(np.linalg.norm(data['exact_qpos'][:,3:7],axis=1)-1)<=1e-6)),bounds=exact(data['exact_input_bounds'],np.tile(BOUNDS,(n,1))),
            clipping=exact(data['exact_applied'],np.clip(data['exact_requested'],-BOUNDS,BOUNDS)),
            previous=exact(data['exact_previous_applied'][1:],data['exact_applied'][:-1]),
            native_boundary=bool(data['native_feedback_boundary_verified'].all()),measurement_boundary=bool(data['no_truth_or_terrain_read_during_command'].all()),
            observer_count=bool((data['native_observer_update_count']==1).all()),mirror_input=bool(data['mirror_previous_applied_matches_physical'].all()),
            heading_helper_off=not data['exact_heading_command'].any(),angular_reference_native=not data['exact_feedback_reference_qvel'][:,3:6].any(),
            lqr_ledger=bool(np.max(abs(ledger-data['exact_lqr_command']))<=1e-10),request_ledger=bool(np.max(abs(request-data['exact_requested']))<=1e-10),
            command_mask=bool(not data['command_held_after_row'][-1]and data['command_held_after_row'][:-1].all()),
            design_bounds=design_bounds_valid(cap))
        with np.load(p['rollout'],allow_pickle=False)as z:
            for name,key in [('time_s','time_s'),('qpos','exact_qpos'),('qvel','exact_qvel'),('reference_xy','exact_reference_xy')]:guards['rollout_encoding_'+name]=exact(z[name],data[key].astype(z[name].dtype))
        if case=='eight_m100_N':
            lead={key:exact(data[key],historical[key])for key in historical};assert len(lead)==79 and all(lead.values())
        m=metrics(data,route,end);complete=bool(summary.get('completed',False)and abs(m['actual_end_s']-end)<=1e-8 and not outcome.get('physical_failure'))
        results[case]=dict(metrics=m,integrity=guards,screen=screens(m,complete,finite,all(guards.values()),defs),lqr_ledger_max_error=float(np.max(abs(ledger-data['exact_lqr_command']))),request_ledger_max_error=float(np.max(abs(request-data['exact_requested']))))
        banks[case]={k:prov[k]for k in ['fixed_bank_numeric_sha256','fixed_bank_bytes_sha256']}
    assert len({json.dumps(v,sort_keys=True)for v in banks.values()})==1
    decision=all(x['screen']['passed']for x in results.values())
    save(out/'report.json',dict(iteration='I-91',all_nine_pass=decision,cases=results,lead_all79_exact=lead,fixed_bank_identities=banks,definitions=defs,no_new_physics=True,not_hardware_validation=True))
    assert sources()==reg['source_sha256']
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p)for p in sorted(out.iterdir())if p.is_file()}))
    print(json.dumps(dict(cases=len(results),all_nine_pass=decision,lead_all79_exact=all(lead.values()))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true');p.add_argument('--runs',type=Path);p.add_argument('--seal',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register_only:register()
    else:
        if any(x is None for x in [a.runs,a.seal,a.output]):p.error('runs, seal and output are required')
        verify(a)
