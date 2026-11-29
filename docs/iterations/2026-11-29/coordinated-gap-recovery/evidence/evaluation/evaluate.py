"""I99 descriptive extra gap-drive comparison with unchanged I95 benefit/safety gates."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
DEFS=HERE/'definitions.json'
I91=ROOT/'results/baseline_trajectory_suite_20261128'
CORE=I91/'evaluation/core.py'
ORIGINAL=I91/'campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'


def binding(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return dict(bytes=Path(p).stat().st_size,sha256=h.hexdigest())


def safe(v):
    if isinstance(v,dict):return {str(k):safe(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [safe(x) for x in v]
    if isinstance(v,np.ndarray):return safe(v.tolist())
    if isinstance(v,np.generic):return safe(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v


def write(p,v):
    with Path(p).open('x') as f:json.dump(safe(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m


def mask(t,lo,hi,terminal=True):return (t>=lo-1e-8)&((t<=hi+1e-8) if terminal else (t<hi-1e-8))


def sampled_spans(t,condition):
    ids=np.flatnonzero(condition);out=[]
    if not len(ids):return out
    starts=np.r_[0,np.flatnonzero(np.diff(ids)!=1)+1];ends=np.r_[starts[1:]-1,len(ids)-1]
    for a,b in zip(starts,ends):
        first,last=ids[a],ids[b]
        out.append(dict(start_s=t[first],last_sample_s=t[last],span_s=t[last]-t[first],sample_count=int(last-first+1)))
    return out


def angle(up,target):return np.degrees(np.arctan2(np.linalg.norm(np.cross(up,target),axis=1),np.einsum('ni,ni->n',up,target)))


def stats(t,x,m):
    ids=np.flatnonzero(m&np.isfinite(x));a=x[ids]
    if not len(a):return None
    j=int(np.argmax(a));return dict(maximum=float(a[j]),rms=float(np.sqrt(np.mean(a*a))),peak_time_s=float(t[ids[j]]))


def precision_path(outer,case):return outer/'child/campaign/runs'/case/'precision.npz'


def prefix(raw,stop=45.):
    n=int(round(stop/.005))+1
    if len(raw['time_s'])<n:raise ValueError('Incomplete initial prefix')
    out={k:v[:n].copy() for k,v in raw.items()}
    out['command_held_after_row'][-1]=False
    return out


def raw_native_target_view(raw,features):
    """Same physical trajectory, analysis-only native target at its own state."""
    out={k:v.copy() for k,v in raw.items()}
    q=np.asarray([row['raw_native_reference_quat'] for row in features],float)
    if q.shape!=(len(raw['time_s']),4) or not np.isfinite(q).all():raise AssertionError('Raw-current-native target ledger required')
    out['exact_reference_quat']=q.copy()
    return out


def exact_fields(actual,expected):
    rows=[dict(field=k,bit_exact=actual[k].dtype==v.dtype and actual[k].shape==v.shape and actual[k].tobytes()==v.tobytes()) for k,v in expected.items()]
    assert len(rows)==79 and all(r['bit_exact'] for r in rows)
    return rows


def practical_gates(n,c,defs):
    original=gates('gap',n,c,defs)
    practical=[dict(r) for r in original]
    row=next(r for r in practical if r['name']=='absolute_tilt');row['limit']=defs['practical_absolute_tilt_cap_deg'];row['passed']=bool(row['actual']<=row['limit']+1e-12)
    return original,practical


def first_numeric_difference(t,a,b,fields):
    out={}
    for key in fields:
        equal=np.equal(a[key],b[key])
        if np.issubdtype(a[key].dtype,np.floating):equal|=np.isnan(a[key])&np.isnan(b[key])
        same=np.all(equal.reshape(len(t),-1),axis=1);ids=np.flatnonzero(~same)
        out[key]=None if not len(ids) else float(t[ids[0]])
    return out


def derive(raw,features,route,native,core):
    s=core.signals(raw,route);t=raw['time_s'];n=len(t)
    if len(features)!=n:raise AssertionError('Feature/raw row count mismatch')
    np.testing.assert_allclose([row['time_s'] for row in features],t,atol=1e-8,rtol=0)
    up=core.legacy.rotation(raw['exact_qpos'][:,3:7])[:,:,2]
    raw_native_q=np.array([row['raw_native_reference_quat'] for row in features])
    s['raw_native_up_error_deg']=angle(up,core.legacy.rotation(raw_native_q)[:,:,2])
    s['saved_native_up_error_deg']=angle(up,core.legacy.rotation(native['exact_reference_quat'][:n])[:,:,2])
    acc=np.full(n,np.nan);acc[10:]=np.linalg.norm((raw['exact_qvel'][10:,:3]-raw['exact_qvel'][:-10,:3])/.05,axis=1)
    s['acceleration_50ms_3d_m_s2']=acc
    s['desired_speed_m_s']=np.linalg.norm(raw['exact_reference_velocity_m_s'],axis=1)
    return s


def summarize(raw,features,route,native,core,definitions,summary):
    s=derive(raw,features,route,native,core);t=raw['time_s'];cfg=definitions['gap' if route=='eight' else 'reference']
    windows=dict(whole=[0.,45.],local=cfg['local_window_s']);windows.update(definitions.get('diagnostic_windows',{}))
    if route=='eight':windows['followup']=cfg['followup_window_s']
    else:windows['tail']=cfg['tail_window_s']
    output={}
    keys=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s',
          'native_up_error_deg','raw_native_up_error_deg','saved_native_up_error_deg','absolute_tilt_deg',
          'total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
    for name,(lo,hi) in windows.items():
        m=mask(t,lo,hi);output[name]={}
        for key in keys:
            valid=m.copy()
            if key=='acceleration_50ms_3d_m_s2':valid[:10]=False;valid[10:] &= m[:-10]
            output[name][key]=stats(t,s[key],valid)
    out=dict(windows=output,commands=core.command_metrics(raw),end={key:float(s[key][-1]) for key in keys if key in s},
        feature_enabled=features[0]['variant']!='N',boundary_semantics=definitions['metric_rules']['legacy_boundary_flag'])
    if route=='eight':
        lo,hi=cfg['local_window_s'];low=(s['xy_speed_m_s']<cfg['low_actual_speed_m_s'])&(s['desired_speed_m_s']>cfg['high_desired_speed_m_s'])&mask(t,lo,hi,False)
        spans=sampled_spans(t,low);dur=np.r_[np.diff(t),0.]
        out.update(low_motion_spans=spans,longest_stall_s=max([x['span_s'] for x in spans],default=0.),
            low_motion_exposure_s=float(dur[low].sum()),goal_and_settling_evaluated=False)
    else:
        d91=json.loads((I91/'evaluation/definitions.json').read_text())
        strict,_=core.summarize(raw,summary,'straight',d91)
        out['I91_strict_full_route']=strict
        out['goal_and_settling_evaluated']=True
    return out,s


def check(name,value,limit):return dict(name=name,actual=value,limit=limit,passed=bool(value<=limit+1e-12))


def gates(kind,n,c,defs):
    cfg=defs[kind];shared=defs['shared_safety'];rows=[]
    maxv=lambda arm,w,k:arm['windows'][w][k]['maximum']
    rms=lambda arm,k:arm['windows']['whole'][k]['rms']
    if kind=='gap':
        rows+=[check('gap_stall',c['longest_stall_s'],cfg['maximum_longest_sampled_stall_s']),
               check('local_timed_peak',maxv(c,'local','timed_error_m'),cfg['local_timed_peak_fraction_of_native']*maxv(n,'local','timed_error_m')),
               check('whole_geometric_peak',maxv(c,'whole','geometric_error_m'),maxv(n,'whole','geometric_error_m')+cfg['whole_geometric_peak_allowance_m']),
               check('absolute_tilt',maxv(c,'whole','absolute_tilt_deg'),min(cfg['absolute_tilt_cap_deg'],maxv(n,'whole','absolute_tilt_deg')+cfg['absolute_tilt_allowance_deg'])),
               check('45s_timed_error',c['end']['timed_error_m'],n['end']['timed_error_m']+cfg['endpoint_timed_error_allowance_m'])]
    else:
        rows.append(check('local_geometric_peak',maxv(c,'local','geometric_error_m'),cfg['local_geometric_peak_fraction_of_native']*maxv(n,'local','geometric_error_m')))
        for key in ['timed_error_m','geometric_error_m']:
            rows.append(check('whole_'+key+'_peak',maxv(c,'whole',key),maxv(n,'whole',key)+cfg['whole_timed_and_geometric_peak_allowance_m']))
        rows+=[check('absolute_tilt',maxv(c,'whole','absolute_tilt_deg'),maxv(n,'whole','absolute_tilt_deg')+cfg['absolute_tilt_allowance_deg']),
               check('raw_native_up',maxv(c,'whole','raw_native_up_error_deg'),maxv(n,'whole','raw_native_up_error_deg')+cfg['raw_native_up_allowance_deg'])]
        for key,allowance in [('goal_distance_m','tail_goal_distance_allowance_m'),('xy_speed_m_s','tail_xy_speed_allowance_m_s'),('raw_native_up_error_deg','tail_native_up_allowance_deg'),('absolute_tilt_deg','tail_absolute_tilt_allowance_deg'),('total_angular_speed_rad_s','tail_total_angular_allowance_deg_s')]:
            a=cfg[allowance]*(np.pi/180 if allowance.endswith('deg_s') else 1.)
            rows.append(check('tail_'+key,maxv(c,'tail',key),maxv(n,'tail',key)+a))
        baseline_checks={x['name']:x['passed'] for x in n['I91_strict_full_route']['performance_checks']}
        candidate_checks={x['name']:x['passed'] for x in c['I91_strict_full_route']['performance_checks']}
        newly_failed=[name for name,passed in baseline_checks.items() if passed and not candidate_checks[name]]
        rows.append(dict(name='no_new_I91_strict_failure',actual=newly_failed,limit=[],passed=not newly_failed))
    for key in ['timed_error_m','geometric_error_m']:
        rows.append(check('whole_'+key+'_rms',rms(c,key),cfg['whole_rms_factor']*rms(n,key)+cfg['whole_rms_allowance_m']))
    acc=maxv(n,'whole','acceleration_50ms_3d_m_s2')
    rows.append(check('whole_acceleration',maxv(c,'whole','acceleration_50ms_3d_m_s2'),max(shared['acceleration_factor']*acc,acc+shared['acceleration_absolute_allowance_m_s2'])))
    ang=maxv(n,'whole','total_angular_speed_rad_s')
    rows.append(check('whole_total_angular_speed',maxv(c,'whole','total_angular_speed_rad_s'),max(shared['total_angular_factor']*ang,ang+np.radians(shared['total_angular_absolute_allowance_deg_s']))))
    rows.append(check('clipped_exposure',c['commands']['own']['clipped_any_seconds'],n['commands']['own']['clipped_any_seconds']+shared['clipping_exposure_allowance_s']))
    return rows


def register():
    out=HERE/'registered_stage02';out.mkdir(exist_ok=False)
    files=[Path(__file__).resolve(),DEFS,CORE,I91/'evaluation/definitions.json',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py',ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json']
    write(out/'registration.json',dict(iteration='I-99',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},definitions=json.loads(DEFS.read_text()),no_new_physics_arrays_opened=True))
    for p in files:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())


def run(args):
    reg=json.loads((HERE/'registered_stage02/registration.json').read_text())
    for name,value in reg['sources'].items():assert binding(ROOT/name)==value,name
    defs=reg['definitions'];outers={k:v.resolve() for k,v in [('N',args.native),('G',args.gap),('H',args.candidate)]};case='eight_p090_N'
    files={k:dict(precision=precision_path(o,case),features=o/'feature_rows.jsonl',summary=precision_path(o,case).with_name('summary.json'),outcome=o/'outcome.json') for k,o in outers.items()}
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    write(out/'registered_before_arrays.json',dict(iteration='I-99',utc=datetime.now(timezone.utc).isoformat(),inputs={str(p.relative_to(ROOT)):binding(p) for group in files.values() for p in group.values()}))
    data={k:load(f['precision']) for k,f in files.items()};features={k:[json.loads(line) for line in f['features'].read_text().splitlines()] for k,f in files.items()};outcomes={k:json.loads(f['outcome'].read_text()) for k,f in files.items()}
    assert len(data['N']['time_s'])==26601 and outcomes['N']['native_all79_exact'] and outcomes['G']['historical_G_all79_exact']
    parityN=exact_fields(data['N'],load(ORIGINAL))
    gold=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/eight_p090_G/child/campaign/runs/eight_p090_N/precision.npz'
    parityG=exact_fields(data['G'],load(gold))
    assert all(r['native_original_boundary_verified'] for r in features['N'])
    for arm in ['G','H']:assert all(r['candidate_declared_boundary_verified'] for r in features[arm])
    core=module(CORE,'_i99_frozen_core');d91=json.loads((I91/'evaluation/definitions.json').read_text());full={};fullraw={};fullsignals={}
    for arm in ['N','H']:
        strict,signals=core.summarize(data[arm],json.loads(files[arm]['summary'].read_text()),'eight',d91);full[arm]=strict
        rawview=raw_native_target_view(data[arm],features[arm]);rawstrict,_=core.summarize(rawview,json.loads(files[arm]['summary'].read_text()),'eight',d91);fullraw[arm]=rawstrict
        ta=data[arm]['time_s'];acc=np.full(len(ta),np.nan);acc[10:]=np.linalg.norm((data[arm]['exact_qvel'][10:,:3]-data[arm]['exact_qvel'][:-10,:3])/.05,axis=1);signals['acceleration_50ms_3d_m_s2']=acc;fullsignals[arm]=signals
    if len(data['H']['time_s'])<9001:
        write(out/'report.json',dict(iteration='I-99',decision='ADVERSE_EARLY_H_STOP',outcomes=outcomes,full_route_used_target=full,full_route_raw_native_target=fullraw,initial_prefix_complete=False,default_adoption=False))
        write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}));return
    common={k:prefix(p) for k,p in data.items()};scores={};signals={}
    for arm,p in common.items():
        score,s=summarize(p,features[arm][:9001],'eight',common['N'],core,defs,json.loads(files[arm]['summary'].read_text()));scores[arm]=score;signals[arm]=s
        closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied'];assert np.max(abs(closure))<1e-11
        score['command_closure_max_abs']=float(np.max(abs(closure)))
    comparisons={}
    for arm in ['G','H']:
        old,new=practical_gates(scores['N'],scores[arm],defs)
        physical=dict(name='no_physical_failure',actual=outcomes[arm]['physical_failure'],limit=None,passed=outcomes[arm]['physical_failure'] is None);old.append(physical);new.append(dict(physical))
        comparisons[arm]=dict(original_I95_checks=old,practical_I99_checks=new,original_I95_passed=all(r['passed'] for r in old),practical_I99_passed=all(r['passed'] for r in new))
    report=dict(iteration='I-99',definitions=defs,native_all79_parity=parityN,historical_G_all79_parity=parityG,outcomes=outcomes,prefix=scores,comparisons=comparisons,full_route_used_target=full,full_route_raw_native_target=fullraw,
        first_N_to_H_s=first_numeric_difference(common['N']['time_s'],common['N'],common['H'],['exact_qpos','exact_qvel','exact_applied','exact_reference_quat','exact_support_command','exact_estimated_normal']),
        decision='INITIAL_PRACTICAL_PASS_REQUIRES_ROOT_REVIEW' if comparisons['H']['practical_I99_passed'] else 'INITIAL_PRACTICAL_CRITERIA_FAILED',no_automatic_adoption=True,
        qualification='Absolute15deg criterion declared before physics; unchanged original I95 gatevector visible. Full133 N/H USED-target and RAW-CURRENT-NATIVE-target strict vectors both reported. Same physical recording, analysis-only reference replacement, not another rollout. Full acceptance cannot rely only on moved H target. G not retroactively adopted.')
    write(out/'report.json',report)
    np.savez_compressed(out/'prefix_signals.npz',**{arm+'__'+k:v for arm,s in signals.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(9001,)})
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
    for arm,s in signals.items():
        for ax,key,scale in zip(axes,['geometric_error_m','timed_error_m','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=arm)
    for ax,label in zip(axes,['Path(mm)','Timed(mm)','Tilt(deg)','Rotation(deg/s)','50ms acceleration(m/s²)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend();ax.axvspan(40,45,color='gray',alpha=.1)
    axes[-1].set_xlabel('Physical time(s); common0–45prefix only');fig.tight_layout();fig.savefig(out/'prefix.png',dpi=130);fig.savefig(out/'prefix.pdf');plt.close(fig)
    np.savez_compressed(out/'full_signals.npz',**{arm+'__'+k:v for arm,s in fullsignals.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(len(s['time_s']),)})
    fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
    for arm,s in fullsignals.items():
        for ax,key,scale in zip(axes,['geometric_error_m','timed_error_m','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=arm)
    for ax,label in zip(axes,['Path(mm)','Timed(mm)','Tilt(deg)','Rotation(deg/s)','50ms acceleration(m/s²)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend();ax.axvspan(123,133,color='gray',alpha=.1)
    axes[-1].set_xlabel('Physical time(s); actual N/H full133s, goal hold123–133');fig.tight_layout();fig.savefig(out/'full_NH.png',dpi=130);fig.savefig(out/'full_NH.pdf');plt.close(fig)
    write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(safe(dict(decision=report['decision'],Hfailed=[r for r in comparisons['H']['practical_I99_checks'] if not r['passed']],full_decisions={k:v['decision'] for k,v in full.items()}))))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--native',type=Path);p.add_argument('--gap',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);args=p.parse_args()
    if args.register:register()
    else:run(args)
