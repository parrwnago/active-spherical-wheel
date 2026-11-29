"""I104 full-route and goal response; preserved I99 H/N baselines."""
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
        scope=bool(outcome.get('declared_goal_heading_scope_verified') and outcome.get('H_prefix_parity_passed') and outcome.get('source_inputs_unchanged'))
        result[label]=dict(valid=bool(all(unchanged.values()) and scope),unchanged_native_integrity_except_free_heading=unchanged,
            declared_goal_scope_verified=scope,native_free_heading_actual=score['integrity']['free_heading'],original_native_evidence_valid=score['evidence_valid'],original_native_decision=score['decision'],
            all12_performance_checks_passed=score['performance_passed'],performance_thresholds_unchanged=True,
            qualification='Native-only free-heading integrity remains truthfully false when goal brake acts. Separate experimental goal-policy scope replaces only that requirement; no native-only PASS is claimed.')
    return result


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    sources=[Path(__file__).resolve(),DEFS,CORE,I91/'evaluation/definitions.json',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
    write(out/'registration.json',dict(iteration='I-104',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in sources},definitions=json.loads(DEFS.read_text()),no_new_K_arrays_opened=True))
    for p in sources:
        q=out/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())


def run(a):
    reg=json.loads((HERE/'registered_stage01/registration.json').read_text())
    for name,value in reg['sources'].items():assert binding(ROOT/name)==value,name
    outers=dict(N=OLD/'campaign/eight_p090_N',H=OLD/'campaign/eight_p090_H',J=ROOT/'results/goal_balance_release_20261129/campaign/eight_p090_J',K=a.candidate.resolve())
    paths={k:dict(precision=o/'child/campaign/runs/eight_p090_N/precision.npz',features=o/'feature_rows.jsonl',summary=o/'child/campaign/runs/eight_p090_N/summary.json',outcome=o/'outcome.json') for k,o in outers.items()}
    prior_report=OLD/'evaluation/completed_stage01/report.json';proof=a.candidate.resolve()/'H_prefix_parity_receipt.json'
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    write(out/'registered_before_arrays.json',dict(iteration='I-104',utc=datetime.now(timezone.utc).isoformat(),inputs={str(p.relative_to(ROOT)):binding(p) for group in paths.values() for p in group.values()},reused_I99_report=binding(prior_report),K_H_prefix_proof=binding(proof)))
    core=module(CORE,'_i104_core');d91=json.loads((I91/'evaluation/definitions.json').read_text());data={k:load(p['precision']) for k,p in paths.items()};used={};raw={};series={};windows={};outcomes={}
    for arm,p in data.items():
        assert len(p['time_s'])<=26601;rows=[json.loads(line) for line in paths[arm]['features'].read_text().splitlines()];assert len(rows)==len(p['time_s'])
        outcomes[arm]=json.loads(paths[arm]['outcome'].read_text());summary=json.loads(paths[arm]['summary'].read_text())
        actual,s=core.summarize(p,summary,'eight',d91);rawscore,_=core.summarize(raw_view(p,rows),summary,'eight',d91);used[arm]=actual;raw[arm]=rawscore
        t=p['time_s'];acc=np.full(len(t),np.nan);acc[10:]=np.linalg.norm((p['exact_qvel'][10:,:3]-p['exact_qvel'][:-10,:3])/.05,axis=1);s['acceleration_50ms_3d_m_s2']=acc;series[arm]=s;windows[arm]={}
        for name,(lo,hi) in reg['definitions']['windows'].items():
            mask=core.mask(t,lo,hi);windows[arm][name]={}
            for key in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2']:
                chosen=mask.copy()
                if key.startswith('acceleration'):chosen[:10]=False;chosen[10:] &= mask[:-10]
                windows[arm][name][key]=stat(t,s[key],chosen)
        closure=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta'])-p['exact_applied'];assert np.max(abs(closure))<1e-11
    prior=json.loads(prior_report.read_text());policy=declared_policy_views(used['K'],raw['K'],outcomes['K']);report=dict(iteration='I-104',definitions=reg['definitions'],outcomes=outcomes,full_route_used_target=used,full_route_raw_native_target=raw,windows=windows,H_prefix_parity=json.loads(proof.read_text()),unchanged_initial_H_comparison=prior['comparisons']['H'],declared_goal_policy_validity=policy,
        initial_prefix_qualification='Original I99 prefix failures remain failures, unchanged because raw all79 prefix matches H. This is a new goal policy, not retroactive acceptance of H.',decision='DECLARED_GOAL_POLICY_PERFORMANCE_PASS_REQUIRES_ROOT_REVIEW' if policy['used_target']['valid'] and policy['raw_current_native_target']['valid'] and used['K']['performance_passed'] and raw['K']['performance_passed'] else 'DECLARED_GOAL_POLICY_LIMITATIONS_REMAIN',no_automatic_adoption=True,goal_contact_force_qualification='K and J each have1ms122–133 captures but have different normal policies; H/N have no matchedgoal1mscapture. Do not claim pairedH/K1msforce cause.')
    write(out/'report.json',report)
    np.savez_compressed(out/'signals.npz',**{arm+'__'+k:v for arm,s in series.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(len(s['time_s']),)})
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for name,limits in [('full',(0.,133.)),('goal',(122.,133.))]:
        fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
        for arm,s in series.items():
            for ax,key,scale in zip(axes,['geometric_error_m','goal_distance_m','xy_speed_m_s','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=arm)
        for ax,label in zip(axes,['Path(mm)','Goal(mm)','XYspeed(m/s)','Rotation(deg/s)','50ms acceleration(m/s²)']):ax.set_ylabel(label);ax.set_xlim(*limits);ax.grid(alpha=.2);ax.legend();ax.axvspan(123.25,123.75,color='gray',alpha=.1)
        axes[-1].set_xlabel('Physicaltime(s); old N/H/J reused, one freshK');fig.tight_layout();fig.savefig(out/(name+'.png'),dpi=130);fig.savefig(out/(name+'.pdf'));plt.close(fig)
    write(out/'artifact_manifest.json',{p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()})
    print(json.dumps(clean(dict(decision=report['decision'],native_rule_K=used['K']['decision'],declared_policy=policy,goal=used['K']['settling']))))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register:register()
    else:run(a)
