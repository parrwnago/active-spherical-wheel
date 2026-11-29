"""I97 descriptive extra gap-drive comparison with unchanged I95 benefit/safety gates."""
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


def audit_extra(raw,features):
    """Preserve native decomposition and account explicitly for added torque."""
    n=len(raw['time_s']);enabled=features[0]['variant']!='N'
    extra=np.array([r['feature']['extra_presync_command'] if enabled else np.zeros(5) for r in features])
    if extra.shape!=(n,5) or not np.isfinite(extra).all():raise AssertionError('Invalid extra command ledger')
    assert not np.any(extra[:,3:]),'Belts must receive no added command'
    assert np.all(abs(extra[:,:3])<=.1*np.array([1.5,.6,.6])+1e-12),'Frozen extra budgets exceeded'
    native=sum(raw[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
    if enabled:
        np.testing.assert_allclose([r['feature']['native_presync_command'] for r in features],native,rtol=0,atol=1e-11)
        np.testing.assert_allclose([r['feature']['used_presync_command'] for r in features],native+extra,rtol=0,atol=1e-11)
    requested=native+extra+sum(raw[k] for k in ['exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
    np.testing.assert_allclose(requested,raw['exact_requested'],rtol=0,atol=1e-11)
    np.testing.assert_allclose(requested+raw['exact_clipping_command_delta'],raw['exact_applied'],rtol=0,atol=1e-11)
    assert np.array_equal(raw['exact_reference_quat'],np.array([r['raw_native_reference_quat'] for r in features]))
    ids=np.flatnonzero(np.any(extra!=0,axis=1))
    return dict(extra_command_rows=len(ids),first_extra_s=float(raw['time_s'][ids[0]]) if len(ids) else None,
        last_extra_s=float(raw['time_s'][ids[-1]]) if len(ids) else None,
        extra_peak_abs=np.max(abs(extra),axis=0),extra_component_rms=np.sqrt(np.mean(extra*extra,axis=0)),
        command_closure_max_abs=float(np.max(abs(requested-raw['exact_requested']))),
        native_lqr_field_preserved=True,extra_recorded_separately=True)


def native_parity(raw):
    old=load(ORIGINAL);n=len(raw['time_s']);rows=[]
    assert len(old)==len(raw)==79
    for key,value in old.items():
        expected=value[:n].copy()
        if key=='command_held_after_row':expected[-1]=False
        actual=raw[key];rows.append(dict(field=key,bit_exact=actual.dtype==expected.dtype and actual.shape==expected.shape and actual.tobytes()==expected.tobytes()))
    assert all(r['bit_exact'] for r in rows),'Fresh native prefix differs from original I91'
    return rows


def plot_comparison(out,ns,cs,nraw,craw,cfeatures):
    """Fixed whole/local selections, including the complete late follow-up."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    extra=np.array([r['feature']['extra_presync_command'] for r in cfeatures])
    for name,limits in [('whole',(0.,45.)),('gap_and_followup',(25.,45.))]:
        fig,axes=plt.subplots(7,1,figsize=(11,15),sharex=True)
        for label,s in [('Native N',ns),('Extra drive E',cs)]:
            for ax,key,scale in zip(axes[:6],['geometric_error_m','timed_error_m','xy_speed_m_s','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=label)
        axes[2].plot(ns['time_s'],ns['desired_speed_m_s'],'k:',label='Desired speed')
        for index,label in enumerate(['Common shaft','Shell A','Shell B']):axes[6].plot(craw['time_s'],extra[:,index],label=label)
        for ax,ylabel in zip(axes,['Path distance (mm)','Timed error (mm)','XY speed (m/s)','Absolute tilt (deg)','Total rotation (deg/s)','50ms root acceleration (m/s²)','Extra pre-sync torque (Nm)']):
            ax.set_ylabel(ylabel);ax.set_xlim(*limits);ax.grid(alpha=.2);ax.legend(loc='upper right',fontsize=8)
            ax.axvspan(40,45,color='gray',alpha=.10)
        axes[-1].set_xlabel('Physical time (s); new row command acts after recorded state')
        fig.suptitle('I97: bounded extra gap drive; unchanged native LQR, observer, references and limits')
        fig.tight_layout();fig.savefig(out/(name+'.png'),dpi=130);fig.savefig(out/(name+'.pdf'));plt.close(fig)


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
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    paths=[Path(__file__).resolve(),DEFS,CORE,ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py',I91/'evaluation/definitions.json',ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json']
    write(out/'registration.json',dict(iteration='I-97',utc=datetime.now(timezone.utc).isoformat(),
        sources={str(p.relative_to(ROOT)):binding(p) for p in paths},definitions=json.loads(DEFS.read_text()),
        baseline=binding(ORIGINAL),no_new_physics_arrays_opened=True))
    for p in paths:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
    print(out/'registration.json')


def run(args):
    reg=json.loads((HERE/'registered_stage01/registration.json').read_text())
    for name,expected in reg['sources'].items():assert binding(ROOT/name)==expected,name
    assert binding(ORIGINAL)==reg['baseline']
    defs=json.loads(DEFS.read_text());kind=args.feature;cfg=defs[kind]
    native=args.native.resolve();candidate=args.candidate.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    case='eight_p090_N' if kind=='gap' else 'straight_m100_N';route='eight' if kind=='gap' else 'straight'
    paths=[]
    for outer in [native,candidate]:paths+=[precision_path(outer,case),outer/'feature_rows.jsonl',outer/'outcome.json']
    write(out/'registered_before_arrays.json',dict(iteration='I-97',utc=datetime.now(timezone.utc).isoformat(),
        definitions_registration=binding(HERE/'registered_stage01/registration.json'),inputs={str(p.relative_to(ROOT)):binding(p) for p in paths}))
    core=module(CORE,'_i97_frozen_i91_metrics');nraw,craw=load(paths[0]),load(paths[3]);t=nraw['time_s']
    assert len(t)==9001
    parity=native_parity(nraw)
    nfeatures=[json.loads(line) for line in paths[1].read_text().splitlines()];cfeatures=[json.loads(line) for line in paths[4].read_text().splitlines()]
    nout=json.loads(paths[2].read_text());cout=json.loads(paths[5].read_text())
    assert nout['native_all79_exact'] and nout['integrity_passed'] and cout['integrity_passed']
    assert all(row['native_original_boundary_verified'] for row in nfeatures)
    assert all(row['native_original_boundary_verified'] for row in cfeatures)
    assert all(row['candidate_declared_boundary_verified'] for row in cfeatures)
    if len(craw['time_s'])!=9001:
        assert not cout['physical_horizon_reached'] and len(craw['time_s'])<9001
        write(out/'report.json',dict(iteration='I-97',feature=kind,decision='STOP_FEATURE_EARLY_PHYSICAL_STOP',
            native_outcome=nout,candidate_outcome=cout,paired_initial_gate_passed=False,
            full_paired_metrics_complete=False,default_adoption=False,
            candidate_extra_ledger=audit_extra(craw,cfeatures),native_all79_parity=parity,
            scope='Preserved adverse physical early stop; do not call an incomplete45s comparison a completed acceptance test.'))
        write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
        print(json.dumps(dict(feature=kind,decision='STOP_FEATURE_EARLY_PHYSICAL_STOP',candidate_outcome=cout)));return
    assert np.array_equal(t,craw['time_s'])
    nsummary=json.loads((precision_path(native,case).parent/'summary.json').read_text());csummary=json.loads((precision_path(candidate,case).parent/'summary.json').read_text())
    n,ns=summarize(nraw,nfeatures,route,nraw,core,defs,nsummary);c,cs=summarize(craw,cfeatures,route,nraw,core,defs,csummary)
    n['extra_ledger']=audit_extra(nraw,nfeatures);c['extra_ledger']=audit_extra(craw,cfeatures)
    conditions=gates(kind,n,c,defs)
    conditions.append(dict(name='no_physical_failure',actual=cout['physical_failure'],limit=None,passed=cout['physical_failure'] is None))
    passed=all(row['passed'] for row in conditions)
    first=first_numeric_difference(t,nraw,craw,['exact_qpos','exact_qvel','exact_applied','exact_reference_quat','exact_feedback_reference_qvel','exact_estimated_normal'])
    report=dict(iteration='I-97',feature=kind,definitions=defs,native=n,candidate=c,checks=conditions,native_all79_parity=parity,
        paired_initial_gate_passed=passed,decision='DESCRIPTIVE_BENEFIT_AND_SAFETY_PASS_REQUIRES_ROOT_REVIEW' if passed else 'STOP_FEATURE_INITIAL_REGRESSION',
        first_difference_s=first,default_adoption=False,combination_tested=False,
        scope='Descriptive isolated extra-drive trial; unchanged I95 G paired criteria remain transparent. A45s prefix cannot establish full133s arrival/settling. No automatic broader launch.')
    write(out/'report.json',report)
    np.savez_compressed(out/'signals.npz',**{label+'__'+key:value for label,s in [('native',ns),('candidate',cs)] for key,value in s.items() if isinstance(value,np.ndarray) and value.shape[:1]==(len(t),)})
    plot_comparison(out,ns,cs,nraw,craw,cfeatures)
    write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(safe(dict(feature=kind,decision=report['decision'],failed=[x for x in conditions if not x['passed']],first_difference_s=first))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register',action='store_true');p.add_argument('--feature',choices=['gap'],default='gap');p.add_argument('--native',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path)
    a=p.parse_args()
    if a.register:register()
    else:
        if not(a.feature and a.native and a.candidate and a.output):raise ValueError('Feature and both closed run directories/output required')
        run(a)
