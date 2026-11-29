"""I105 full-route and goal response; preserved I99 H/N baselines."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
OLD=ROOT/'results/gap_coordinated_recovery_20261129';I91=ROOT/'results/baseline_trajectory_suite_20261128';CORE=I91/'evaluation/core.py';DEFS=HERE/'definitions.json'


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
def module(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def raw_view(raw,features):
    out={k:v.copy() for k,v in raw.items()};q=np.array([r['raw_native_reference_quat'] for r in features]);assert q.shape==(len(raw['time_s']),4);out['exact_reference_quat']=q;return out
def stat(t,x,mask):
    ids=np.flatnonzero(mask&np.isfinite(x))
    if not len(ids):return None
    j=ids[np.argmax(x[ids])];return dict(maximum=float(x[j]),rms=float(np.sqrt(np.mean(x[ids]**2))),peak_time_s=float(t[j]))


def declared_policy_views(used,raw,outcome):
    result={}
    for label,score in [('used_target',used),('raw_current_native_target',raw)]:
        unchanged={k:v for k,v in score['integrity'].items() if k!='free_heading'}
        scope=bool(outcome.get('declared_goal_heading_scope_verified') and outcome.get('K_prefix_parity_passed') and outcome.get('declared_reaction_consistency_scope_verified') and outcome.get('source_inputs_unchanged'))
        result[label]=dict(valid=bool(all(unchanged.values()) and scope),unchanged_native_integrity_except_free_heading=unchanged,
            declared_goal_scope_verified=scope,native_free_heading_actual=score['integrity']['free_heading'],original_native_evidence_valid=score['evidence_valid'],original_native_decision=score['decision'],
            all12_performance_checks_passed=score['performance_passed'],performance_thresholds_unchanged=True,
            qualification='Native-only free-heading integrity remains false. Separate declared reaction policy validates Kgoal brake plus feedback-private rate/cache scope. All physical performance thresholds unchanged; no native-only PASS or LQRstability proof claimed.')
    return result


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    sources=[Path(__file__).resolve(),DEFS,CORE,I91/'evaluation/definitions.json',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
    kroot=ROOT/'results/goal_heading_brake_20261129'
    baseline=[kroot/'evaluation/completed_stage01/report.json',kroot/'evaluation/completed_stage01/signals.npz',kroot/'evaluation/completed_stage01/registered_before_arrays.json',kroot/'evaluation/completed_stage01/artifact_manifest.json',kroot/'evaluation/registered_stage01/registration.json']
    write(out/'registration.json',dict(iteration='I-105',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in sources},baseline_inputs={str(p.relative_to(ROOT)):binding(p) for p in baseline},definitions=json.loads(DEFS.read_text()),no_new_L_arrays_opened=True))
    for p in sources:
        q=out/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())


def run(a):
    reg=json.loads((HERE/'registered_stage01/registration.json').read_text())
    for name,value in reg['sources'].items():assert binding(ROOT/name)==value,name
    for name,value in reg['baseline_inputs'].items():assert binding(ROOT/name)==value,name
    kroot=ROOT/'results/goal_heading_brake_20261129';prior_path=kroot/'evaluation/completed_stage01/report.json';prior_series=kroot/'evaluation/completed_stage01/signals.npz';prior_registration=kroot/'evaluation/registered_stage01/registration.json'
    outer=a.candidate.resolve();paths=dict(precision=outer/'child/campaign/runs/eight_p090_N/precision.npz',features=outer/'feature_rows.jsonl',summary=outer/'child/campaign/runs/eight_p090_N/summary.json',outcome=outer/'outcome.json',proof=outer/'K_prefix_parity_receipt.json')
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    write(out/'registered_before_arrays.json',dict(iteration='I-105',utc=datetime.now(timezone.utc).isoformat(),inputs={str(p.relative_to(ROOT)):binding(p) for p in list(paths.values())+[prior_path,prior_series,prior_registration]},reuse='N/H/J/K closed I104 metrics and immutable signals reused, no new physical or baseline-analysis trial count. L alone newly scored.'))
    prior=json.loads(prior_path.read_text());prior_reg=json.loads(prior_registration.read_text());assert prior['definitions']['windows']==reg['definitions']['windows'] and prior['definitions']['full_target_views']==reg['definitions']['full_target_views']
    assert prior_reg['sources'][str((I91/'evaluation/definitions.json').relative_to(ROOT))]==binding(I91/'evaluation/definitions.json')
    core=module(CORE,'_i105_core');d91=json.loads((I91/'evaluation/definitions.json').read_text());p=load(paths['precision']);rows=[json.loads(line) for line in paths['features'].read_text().splitlines()];assert len(rows)==len(p['time_s'])
    outcome=json.loads(paths['outcome'].read_text());summary=json.loads(paths['summary'].read_text());actual,sl=core.summarize(p,summary,'eight',d91);rawscore,_=core.summarize(raw_view(p,rows),summary,'eight',d91)
    for score,reference in [(actual,prior['full_route_used_target']['K']),(rawscore,prior['full_route_raw_native_target']['K'])]:assert [(r['name'],r['limit']) for r in score['performance_checks']]==[(r['name'],r['limit']) for r in reference['performance_checks']]
    used=dict(prior['full_route_used_target']);raw=dict(prior['full_route_raw_native_target']);used['L']=actual;raw['L']=rawscore
    outcomes=dict(prior['outcomes']);outcomes['L']=outcome;windows=dict(prior['windows'])
    old=load(prior_series);series={arm:{key.split('__',1)[1]:v for key,v in old.items() if key.startswith(arm+'__')} for arm in ['N','H','J','K']}
    t=p['time_s'];acc=np.full(len(t),np.nan);acc[10:]=np.linalg.norm((p['exact_qvel'][10:,:3]-p['exact_qvel'][:-10,:3])/.05,axis=1);sl['acceleration_50ms_3d_m_s2']=acc;series['L']=sl;windows['L']={}
    for name,(lo,hi) in reg['definitions']['windows'].items():
        mask=core.mask(t,lo,hi);windows['L'][name]={}
        for key in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2']:
            chosen=mask.copy()
            if key.startswith('acceleration'):chosen[:10]=False;chosen[10:] &= mask[:-10]
            windows['L'][name][key]=stat(t,sl[key],chosen)
    closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied'];assert np.max(abs(closure))<1e-11
    changed=[]
    for i,row in enumerate(rows):
        d=row['feature']['reaction_consistency']
        np.testing.assert_array_equal(d['raw_native_reference_qvel'],p['exact_reference_qvel'][i])
        np.testing.assert_array_equal(d['actual_feedback_reference_qvel'],p['exact_feedback_reference_qvel'][i])
        np.testing.assert_array_equal(d['actual_used_LQR'],p['exact_lqr_command'][i])
        if not np.array_equal(d['raw_native_reference_qvel'],d['private_input_reference_qvel']):changed.append(i)
    policy=declared_policy_views(actual,rawscore,outcome)
    report=dict(iteration='I-105',definitions=reg['definitions'],outcomes=outcomes,full_route_used_target=used,full_route_raw_native_target=raw,windows=windows,K_prefix_parity=json.loads(paths['proof'].read_text()),unchanged_initial_H_comparison=prior['unchanged_initial_H_comparison'],declared_goal_reaction_policy_validity=policy,
        reaction_consistency_summary=dict(private_reference_changed_rows=len(changed),first_changed_s=float(t[changed[0]]) if changed else None,raw_outer_reference_and_cache_scope_unchanged=True,command_closure_max_abs=float(np.max(abs(closure))),counterfactual_scope='Raw same-state -Ke comparison is PRE-SYNC algebra only, not a full rawK physical/preview forecast. Effective free-rate feedback masking; no LQR stability proof.'),
        baseline_reuse=dict(report=binding(prior_path),series=binding(prior_series),source_registration=binding(prior_registration),metrics_reused_for=['N','H','J','K'],windows_and_performance_thresholds_verified_identical=True,no_new_baseline_episode_or_analysis_count=True),
        initial_prefix_qualification='Original I99 prefix failures remain failures, unchanged before goal. Corrected K negative outcome retained.',
        decision='DECLARED_REACTION_POLICY_PERFORMANCE_PASS_REQUIRES_ROOT_REVIEW' if policy['used_target']['valid'] and policy['raw_current_native_target']['valid'] and actual['performance_passed'] and rawscore['performance_passed'] else 'DECLARED_REACTION_POLICY_LIMITATIONS_REMAIN',no_automatic_adoption=True)
    write(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{arm+'__'+k:v for arm,s in series.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(len(s['time_s']),)})
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for name,limits in [('full',(0.,133.)),('goal',(122.,133.))]:
        fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
        for arm,s in series.items():
            for ax,key,scale in zip(axes,['geometric_error_m','goal_distance_m','xy_speed_m_s','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=arm)
        for ax,label in zip(axes,['Path(mm)','Goal(mm)','XYspeed(m/s)','Rotation(deg/s)','50ms acceleration(m/s²)']):ax.set_ylabel(label);ax.set_xlim(*limits);ax.grid(alpha=.2);ax.legend();ax.axvspan(123.25,123.75,color='gray',alpha=.1)
        axes[-1].set_xlabel('Physicaltime(s); N/H/J/K reused, one freshL');fig.tight_layout();fig.savefig(out/(name+'.png'),dpi=130);fig.savefig(out/(name+'.pdf'));plt.close(fig)
    write(out/'artifact_manifest.json',{p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()})
    print(json.dumps(clean(dict(decision=report['decision'],declared_policy=policy,goal=actual['settling']))))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register:register()
    else:run(a)
