"""I100 stage02 primary reduction: frozen definitions, nested feature-ledger correction."""
from pathlib import Path
from datetime import datetime, timezone
import argparse, hashlib, importlib.util, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
I91=ROOT/'results/baseline_trajectory_suite_20261128'
CORE=I91/'evaluation/core.py'
BASE=I91/'campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz'
DEFS={'iteration': 'I-100', 'route': 'straight', 'shaft_start_rad': -1.0, 'initial_yaw_deg': 113, 'full_stop_s': 45.0, 'expected_rows': 9001, 'control_dt_s': 0.005, 'intervention_half_open_s': [20.59, 21.0], 'windows': {'before': [20.43, 20.585], 'primary': [20.59, 21.0], 'event': [20.0, 24.0], 'followup': [21.0, 24.0], 'full': [0.0, 45.0], 'final': [43.0, 45.0]}, 'snapshots_s': [20.43, 20.585, 20.59, 20.595, 20.8, 21.0, 24.0, 45.0], 'interpretation': 'Time-gated belt-B feedback ablation is a causal probe, not a deployable policy or adoption. Native references, K/error, feedforward and other channels retained.', 'acceleration': '50ms root velocity difference; both endpoints in each window.', 'angle': 'Own native target and saved N target at matched physical clock; absolute tilt separate.', 'no_adoption_gate': True, 'no_outcome_tuning': True, 'upstream_byte_parity_through_s': 20.585}

def binding(p):
    p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v

def write(p,v):
    with Path(p).open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')

def arrays(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}

def paths(outer):
    precision=list(outer.glob('child/campaign/runs/*/precision.npz'))
    assert len(precision)==1
    return dict(precision=precision[0],summary=precision[0].with_name('summary.json'),
        outcome=outer/'outcome.json',features=outer/'feature_rows.jsonl')

def register():
    out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False)
    assert json.loads((HERE/'definitions.json').read_text())==DEFS
    sources=[Path(__file__).resolve(),CORE,I91/'evaluation/definitions.json',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
    write(out/'registration.json',dict(utc=datetime.now(timezone.utc).isoformat(),definitions=DEFS,
        sources={str(p.relative_to(ROOT)):binding(p) for p in sources},known_baseline=binding(BASE),
        scope='Frozen before I100 physical arrays; descriptive causal probe, no deployment/adoption gate.'))
    print(str(out/'registration.json'))

def stat(t,x,m):
    m=m&np.isfinite(x)
    if not m.any():return None
    ids=np.flatnonzero(m);j=ids[np.argmax(x[ids])]
    return dict(maximum=float(x[j]),peak_time_s=float(t[j]),rms=float(np.sqrt(np.mean(x[m]**2))))


def audit_feedback_mask(raw,rows,arm):
    n=len(raw['time_s']);delta=np.array([r['feature']['feedback_mask_delta'] if arm=='Z' else np.zeros(5) for r in rows])
    if delta.shape!=(n,5) or np.any(delta[:,:4]):raise AssertionError('Only belt-B feedback may change')
    indices=np.rint(raw['time_s']/.005).astype(int);active=(indices>=4118)&(indices<4200)
    expected=np.zeros((n,5))
    if arm=='Z':expected[active,4]=-raw['exact_lqr_command'][active,4]
    np.testing.assert_array_equal(delta,expected)
    native=sum(raw[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
    if arm=='Z':
        np.testing.assert_allclose([r['feature']['native_presync_command'] for r in rows],native,atol=1e-11,rtol=0)
        np.testing.assert_allclose([r['feature']['used_presync_command'] for r in rows],native+delta,atol=1e-11,rtol=0)
        assert all(r['candidate_declared_boundary_verified'] and r['native_original_boundary_verified'] for r in rows)
    requested=native+delta+sum(raw[k] for k in ['exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
    np.testing.assert_allclose(raw['exact_requested'],requested,atol=1e-11,rtol=0)
    np.testing.assert_allclose(raw['exact_applied'],requested+raw['exact_clipping_command_delta'],atol=1e-11,rtol=0)
    return dict(active_rows=int(active.sum()) if arm=='Z' else 0,mask_peak_abs=np.max(abs(delta),axis=0),command_closure_max_abs=float(np.max(abs(raw['exact_requested']-requested))),native_lqr_ledger_preserved=True,mask_separate=True)

def run(args):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    assert reg['definitions']==DEFS
    for name,b in reg['sources'].items():assert binding(ROOT/name)==b,name
    assert binding(BASE)==reg['known_baseline']
    pp={name:paths(p.resolve()) for name,p in [('N',args.native),('Z',args.candidate)]}
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    inputs=[BASE,regpath]+[p for family in pp.values() for p in family.values() if p.exists()]
    write(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),
        inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},definitions=DEFS))
    spec=importlib.util.spec_from_file_location('i100_i91_core',CORE);core=importlib.util.module_from_spec(spec);spec.loader.exec_module(core)
    raw={k:arrays(p['precision']) for k,p in pp.items()};original=arrays(BASE)
    parity={k:k in raw['N'] and raw['N'][k].dtype==v.dtype and raw['N'][k].shape==v.shape and raw['N'][k].tobytes()==v.tobytes() for k,v in original.items()}
    assert len(parity)==79 and all(parity.values())
    t=raw['N']['time_s'];assert len(t)==DEFS['expected_rows'] and abs(t[-1]-45)<1e-8
    tc=raw['Z']['time_s'];assert np.array_equal(t[:len(tc)],tc)
    prefix=4118
    upstream={k:raw['N'][k][:prefix].dtype==raw['Z'][k][:prefix].dtype and raw['N'][k][:prefix].shape==raw['Z'][k][:prefix].shape and raw['N'][k][:prefix].tobytes()==raw['Z'][k][:prefix].tobytes() for k in raw['N']}
    assert len(upstream)==79 and all(upstream.values()),'Upstream pre-ablation burst changed'
    first={}
    n=min(len(t),len(tc))
    for key in ['exact_qpos','exact_qvel','exact_applied','exact_estimated_normal','exact_reference_quat']:
        diff=raw['N'][key][:n]!=raw['Z'][key][:n]
        while diff.ndim>1:diff=diff.any(axis=-1)
        ids=np.flatnonzero(diff);first[key]=float(t[ids[0]]) if len(ids) else None
    defs=json.loads((I91/'evaluation/definitions.json').read_text());allseries={};reports={}
    saved=core.legacy.rotation(raw['N']['exact_reference_quat'])[:,:,2]
    for arm,p in raw.items():
        ta=p['time_s'];n=len(ta);s=core.signals(p,'straight');up=core.legacy.rotation(p['exact_qpos'][:,3:7])[:,:,2]
        s['saved_N_up_error_deg']=np.degrees(np.arctan2(np.linalg.norm(np.cross(up,saved[:n]),axis=1),np.sum(up*saved[:n],axis=1)))
        acc=np.full(n,np.nan);acc[10:]=np.linalg.norm((p['exact_qvel'][10:,:3]-p['exact_qvel'][:-10,:3])/.05,axis=1)
        s['acceleration_50ms_3d_m_s2']=acc
        windows={}
        for name,(lo,hi) in DEFS['windows'].items():
            mask=core.mask(ta,lo,hi)
            windows[name]={}
            for key in ['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']:
                m=mask.copy()
                if key.startswith('acceleration'):m[:10]=False;m[10:] &= mask[:-10]
                windows[name][key]=stat(ta,s[key],m)
        summary=json.loads(pp[arm]['summary'].read_text());strict,_=core.summarize(p,summary,'straight',defs)
        rows=[json.loads(x) for x in pp[arm]['features'].read_text().splitlines()]
        assert len(rows)==n
        change=[r for r in rows if np.any(r.get('feature',{}).get('feedback_mask_delta',np.zeros(5)))]
        snaps=[]
        for target in DEFS['snapshots_s']:
            if target>ta[-1]+1e-8:continue
            j=int(np.argmin(abs(ta-target)));assert abs(ta[j]-target)<1e-8
            snaps.append(dict(time_s=ta[j],signals={k:v[j] for k,v in s.items() if np.ndim(v)==1 and len(v)==n},
                truth_loads_N=p['truth_patch_loads_N'][j],inferred_loads_N=p['exact_estimated_support_loads_N'][j],
                preceding_input=p['exact_previous_applied'][j],new_input_after_state=p['exact_applied'][j],feature=rows[j]))
        reports[arm]=dict(rows=n,windows=windows,strict_I91=strict,snapshots=snaps,
            mask_ledger=audit_feedback_mask(p,rows,arm),
            feedback_mask_nonzero_rows=len(change),first_feedback_mask_s=change[0]['time_s'] if change else None,
            outer_outcome=json.loads(pp[arm]['outcome'].read_text()))
        allseries[arm]=s
    write(out/'report.json',dict(iteration='I-100',definitions=DEFS,native_all79_parity=parity,upstream_all79_parity=upstream,
        first_difference_s=first,arms=reports,decision='DESCRIPTIVE_CAUSAL_PROBE_NO_DEFAULT_PROMOTION'))
    np.savez_compressed(out/'signals.npz',**{a+'__'+k:v for a,s in allseries.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(len(s['time_s']),)})
    for label,xlim in [('event',(20.,24.)),('full',(0.,45.))]:
        fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
        for a,s in allseries.items():
            for ax,key,scale in zip(axes,['geometric_error_m','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=a)
        for ax,ylabel in zip(axes,['Path distance (mm)','Native up error (deg)','Absolute tilt (deg)','Total rotation (deg/s)','50ms root acceleration (m/s²)']):
            ax.set_ylabel(ylabel);ax.set_xlim(*xlim);ax.axvspan(20.590,21.000,color='gray',alpha=.12);ax.grid(alpha=.2);ax.legend()
        axes[-1].set_xlabel('Physical time (s)');fig.suptitle('I100: time-gated belt-B feedback ablation; native references/feedforward and limits')
        fig.tight_layout();fig.savefig(out/(label+'.png'),dpi=130);fig.savefig(out/(label+'.pdf'));plt.close(fig)
    write(out/'manifest.json',{p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()})
    print(json.dumps(clean(dict(output=str(out),first_difference_s=first,decisions={a:r['strict_I91']['decision'] for a,r in reports.items()}))))

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true')
    ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    if args.register:register()
    else:run(args)
