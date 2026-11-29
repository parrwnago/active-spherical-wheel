"""Independent I96 reduction; new physical arrays opened only after pair closes.

Direct NumPy geometry, rotations, clocks and statistics; shared frozen I91 core
is used only for strict acceptance screens, with candidate lookup qualification.
No primary reducer functions, controller updates or simulation calls are used.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse, hashlib, importlib.util, json, shutil
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I91=ROOT/'results/baseline_trajectory_suite_20261128'
OLD=I91/'campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'
CORE=I91/'evaluation/core.py';I91DEFS=I91/'evaluation/definitions.json'
ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
DEFINITIONS=BASE/'analysis/definitions.json'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
    if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    return x
def write(p,x):
    with p.open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def mod(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def exact(a,b):return a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()
def mask(t,a,b):return (t>=a-1e-8)&(t<=b+1e-8)
def first(t,a,b):
    n=min(len(a),len(b));v=a[:n]!=b[:n]
    while v.ndim>1:v=v.any(axis=-1)
    ids=np.flatnonzero(v);return float(t[ids[0]]) if len(ids) else None
def rotation(q):
    q=np.asarray(q,float).copy();q/=np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
        [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
        [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)
def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))
def polyline(points,line):
    edge=np.diff(line,axis=0);origin=line[:-1];den=np.sum(edge*edge,axis=1);out=[]
    assert np.all(den>0)
    for start in range(0,len(points),64):
        r=points[start:start+64,None,:]-origin[None,:,:]
        u=np.clip(np.sum(r*edge,axis=2)/den,0,1)
        out.extend(np.sqrt(np.min(np.sum((r-u[:,:,None]*edge)**2,axis=2),axis=1)))
    return np.asarray(out)
def stat(t,x,m):
    ids=np.flatnonzero(m&np.isfinite(x))
    if not len(ids):return None
    j=ids[np.argmax(x[ids])]
    return dict(maximum=float(x[j]),rms=float(np.sqrt(np.mean(x[ids]**2))),peak_time_s=float(t[j]))


def series(p,line,saved):
    t=p['time_s'];q=p['exact_qpos'];v=p['exact_qvel'];R=rotation(q[:,3:7]);up=R[:,:,2]
    own=rotation(p['exact_reference_quat'])[:,:,2];omega=np.einsum('nij,nj->ni',R,v[:,3:6])
    acc=np.full(len(t),np.nan);acc[10:]=np.linalg.norm(v[10:,:3]-v[:-10,:3],axis=1)/.05
    return dict(timed_error_m=np.linalg.norm(q[:,:2]-p['exact_reference_xy'],axis=1),
        geometric_error_m=polyline(q[:,:2],line),goal_distance_m=np.linalg.norm(q[:,:2]-line[-1],axis=1),
        xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),
        timed_velocity_residual_m_s=np.linalg.norm(v[:,:2]-p['exact_reference_velocity_m_s'],axis=1),
        native_up_error_deg=angle(up,own),saved_N_up_error_deg=angle(up,saved[:len(t)]),
        absolute_tilt_deg=angle(up,np.tile([0.,0.,1.],(len(t),1))),
        total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),
        world_z_speed_abs_rad_s=abs(omega[:,2]),acceleration_50ms_3d_m_s2=acc)


def feature_audit(path,p,arm):
    count=active=changed=0;first_changed=None
    for i,line in enumerate(path.open()):
        row=json.loads(line);count+=1;t=float(p['time_s'][i]);assert abs(row['time_s']-t)<1e-8
        assert row['estimator']['native_hold_axis']==row['estimator']['passed_hold_axis']
        np.testing.assert_array_equal(row['raw_native_reference_quat'],p['exact_reference_quat'][i])
        if arm=='N':assert row['native_original_boundary_verified'];continue
        assert row['candidate_declared_boundary_verified'];f=row['feature'];step=int(round(t/.005))
        assert f['control_index']==step and f['active_window']==(20360<=step<20840)
        active+=int(f['active_window']);is_changed=bool(f['gain_changed']);changed+=int(is_changed)
        np.testing.assert_array_equal(f['used_gain'],p['exact_feedback_gain'][i])
        np.testing.assert_array_equal(f['error'],p['exact_error'][i])
        np.testing.assert_array_equal(f['native_qref'],p['exact_reference_qpos'][i])
        np.testing.assert_array_equal(f['native_vref'],p['exact_reference_qvel'][i])
        assert f['original_feedback_calls']==1 and f['estimator_or_preview_calls_added']==0
        assert is_changed==(not np.array_equal(f['raw_native_gain'],f['used_gain']))
        if is_changed:
            assert f['active_window']
            if first_changed is None:first_changed=t
    assert count==len(p['time_s'])
    return dict(rows=count,active_rows=active,gain_changed_rows=changed,first_gain_changed_s=first_changed,
        all_scope_checks_passed=True,airborne_load_qualification='Feature loads are current measurements; held-gain weights may be from the prior touching row.')


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    sources=[Path(__file__).resolve(),HERE/'test_verify.py',CORE,I91DEFS,ROUTE,DEFINITIONS,
        BASE/'analysis/registered_stage01/registration.json',BASE/'analysis/registered_stage02/registration.json']
    definitions=json.loads(DEFINITIONS.read_text())
    assert definitions==json.loads((BASE/'analysis/registered_stage01/registration.json').read_text())['definitions']
    assert definitions==json.loads((BASE/'analysis/registered_stage02/registration.json').read_text())['definitions']
    write(out/'registration.json',dict(utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in sources},
        baseline=binding(OLD),definitions=definitions,new_physics_arrays_opened=False,
        scope='Independent direct NumPy arithmetic; original analytic route. Frozen I91 core for strict screens only. Primary stage02 schema correction bound; no definitions or policy changes.'))
    for p in sources:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)


def run(args):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    for name,value in reg['sources'].items():assert binding(ROOT/name)==value,name
    assert binding(OLD)==reg['baseline']
    outer={k:p.resolve() for k,p in [('N',args.native),('S',args.candidate)]}
    paths={k:dict(precision=v/'child/campaign/runs/eight_p090_N/precision.npz',
        summary=v/'child/campaign/runs/eight_p090_N/summary.json',feature=v/'feature_rows.jsonl',outcome=v/'outcome.json') for k,v in outer.items()}
    for family in paths.values():assert all(p.exists() for p in family.values()),'Closed pair required'
    out=args.output.resolve();out.mkdir(exist_ok=False)
    write(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),
        inputs={str(p.relative_to(ROOT)):binding(p) for f in paths.values() for p in f.values()},baseline=binding(OLD)))
    data={k:load(f['precision']) for k,f in paths.items()};old=load(OLD);native=data['N'];t=native['time_s']
    parity={k:exact(native[k],v) for k,v in old.items()};assert len(parity)==79 and all(parity.values())
    assert len(t)==26601 and abs(t[-1]-133)<1e-8 and np.array_equal(t[:len(data['S']['time_s'])],data['S']['time_s'])
    firstdiff={k:first(t,native[k],data['S'][k]) for k in old}
    route=mod(ROUTE,'_i96_independent_geometry').make_route('eight')
    line=route.origin+np.array([route.rotation@route.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    core=mod(CORE,'_i96_strict_only_core');saved=rotation(native['exact_reference_quat'])[:,:,2]
    report=dict(native_all79_exact=parity,first_difference_s=firstdiff,definitions=reg['definitions'],arms={},no_adoption_gate=True)
    for arm,p in data.items():
        ta=p['time_s'];s=series(p,line,saved);windows={}
        for name,(a,b) in reg['definitions']['windows'].items():
            m=mask(ta,a,b);windows[name]={}
            for key,value in s.items():
                used=m.copy()
                if key.startswith('acceleration'):used[:10]=False;used[10:] &= m[:-10]
                windows[name][key]=stat(ta,value,used)
        strict,_=core.summarize(p,json.loads(paths[arm]['summary'].read_text()),'eight',json.loads(I91DEFS.read_text()))
        feat=feature_audit(paths[arm]['feature'],p,arm)
        assert np.array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
        assert np.array_equal(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']))
        assert p['no_truth_or_terrain_read_during_command'].all() and np.all(p['native_observer_update_count']==1)
        closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied']
        assert np.max(abs(closure))<1e-11
        report['arms'][arm]=dict(rows=len(ta),windows=windows,strict_I91=strict,feature_audit=feat,command_component_closure_max_abs=float(np.max(abs(closure))))
    write(out/'report.json',report)
    if args.primary:
        primary=json.loads(args.primary.read_text());comparisons=[]
        def compare(name,a,b):
            if a is None or b is None:ok=a is b
            elif isinstance(a,(int,float)) and not isinstance(a,bool):ok=abs(a-b)<=1e-10
            else:ok=a==b
            comparisons.append(dict(name=name,agreed=bool(ok),independent=a,primary=b))
        for arm in ['N','S']:
            for window,family in report['arms'][arm]['windows'].items():
                for key,value in family.items():
                    other=primary['arms'][arm]['windows'][window][key]
                    if value is None:compare(f'{arm}.{window}.{key}',None,other)
                    else:
                        for statname,num in value.items():compare(f'{arm}.{window}.{key}.{statname}',num,other[statname])
            compare(arm+'.strict_checks',report['arms'][arm]['strict_I91']['performance_checks'],primary['arms'][arm]['strict_I91']['performance_checks'])
            for key in ['gain_changed_rows','first_gain_changed_s']:compare(arm+'.'+key,report['arms'][arm]['feature_audit'][key],primary['arms'][arm][key])
        for key,value in primary['first_difference_s'].items():compare('first.'+key,firstdiff[key],value)
        write(out/'comparison.json',dict(primary=binding(args.primary),all_agree=all(r['agreed'] for r in comparisons),comparisons=comparisons))
        assert all(r['agreed'] for r in comparisons),'Independent reduction discrepancy retained'
    write(out/'artifact_manifest.json',{p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()})
    print(json.dumps(dict(output=str(out),independent_verification_passed=True,primary_compared=args.primary is not None)))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true')
    ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);ap.add_argument('--primary',type=Path);args=ap.parse_args()
    if args.register:register()
    else:run(args)
