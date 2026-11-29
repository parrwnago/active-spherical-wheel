"""Registered saved-state I96 lookup shadows and posthoc I95 R jerk audit.

No new dynamics. Shadow commands use each original state's SAME error/support
and omit later transition/fade re-execution; they are not predicted rollouts.
Direct motor-reaction coefficients are not full contact-mediated acceleration.
"""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,csv,shutil
import numpy as np
from lookup import BranchGainLookup

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/baseline_trajectory_suite_20261128';I95=HERE.parent
BANK=ROOT/'generated/offroad/flat/control_schedule.npz'
NAMES=['shell_A','shell_B','belt_A','belt_B'];MODES=['native','restricted','shaft_only']
GROUPS=dict(position=slice(0,3),attitude=slice(3,6),joint_angle=slice(6,9),body_velocity=slice(9,12),body_angular_velocity=slice(12,15),joint_velocity=slice(15,18))


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v
def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False);f.write('\n')


def main():
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
    cases={}
    for case in ['eight_p030_N','eight_p090_N']:
        folder=OLD/'campaign/runs'/case/'child/campaign/runs'/case
        cases[case]=dict(precision=folder/'precision.npz',window=[102.,103.3],snapshots=[102.115,102.3,102.565,102.575,102.7,102.76,102.89,103.,103.21])
    cases['straight_m100_R']=dict(precision=I95/'campaign_stage02/straight_m100_R/child/campaign/runs/straight_m100_N/precision.npz',window=[31.8,32.4],snapshots=[31.8,32.,32.05,32.1,32.115,32.12,32.125,32.15,32.2,32.3,32.4])
    feature=I95/'campaign_stage02/straight_m100_R/feature_rows.jsonl'
    source=[Path(__file__),HERE/'lookup.py',HERE/'test_lookup.py']
    reg=dict(iteration='I-96 proposed; I-95 supplementary posthoc audit',utc=datetime.now(timezone.utc).isoformat(),source={str(p.relative_to(ROOT)):binding(p) for p in source},inputs={str(p.relative_to(ROOT)):binding(p) for p in [BANK,feature,*[v['precision'] for v in cases.values()]]},selection={k:{x:y for x,y in v.items() if x!='precision'} for k,v in cases.items()},registered_before_new_numeric_reduction=True,scope='Old-data gain lookup shadows; new R32s posthoc inspection, not tuning I95 or changing its gates. No physical outcome or stability claim. Direct carrier reaction about fork-X is cos(shaft)*(K_shellA+K_shellB) error; includes both motor rows, full load weighting, unchanged ordinary shaft row.')
    save(out/'registered_before_arrays.json',reg)
    for path in source:
        dest=out/'source'/path.relative_to(ROOT);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(path,dest)
    with np.load(BANK,allow_pickle=False) as z:b={k:z[k] for k in ['phase_rad','K','regime_code','side_code']}
    supports={}
    for regime in [0,1]:
        for side in [0,1]:
            mask=(b['regime_code']==regime)&(b['side_code']==side)&(abs(b['K'][:,0,4])<=100)
            order=np.argsort(b['phase_rad'][mask]);name=('belt_' if regime else 'shell_')+('B' if side else 'A')
            supports[name]=(b['phase_rad'][mask][order],b['K'][mask][order])
    lookup=BranchGainLookup(supports)
    features={};last_changed=None
    with feature.open() as f:
        for line in f:
            row=json.loads(line);at=row['time_s'];d=row['feature']
            if d.get('changed'):last_changed=at
            if 31.8-1e-8<=at<=32.4+1e-8:features[round(at,6)]=dict(d,last_changed_time_s=last_changed)
    results={};compact=[]
    for case,config in cases.items():
        with np.load(config['precision'],allow_pickle=False) as z:p={k:z[k] for k in z.files}
        t=p['time_s'];indices=np.flatnonzero((t>=config['window'][0]-1e-8)&(t<=config['window'][1]+1e-8))
        snapshots=[];stats={mode:dict(positive_roll_rows=0,positive_roll_rate_rows=0,changed_gain_rows=0,max_abs_gain_change=0.,max_presync_command_change=0.) for mode in MODES};maxclosure=0.;records=[]
        for i in indices:
            shaft=p['exact_qpos'][i,7];c=np.cos(shaft);phase=p['exact_effective_phase_rad'][i];K=p['exact_feedback_gain'][i];e=p['exact_error'][i]
            loads=dict(zip(NAMES,p['exact_estimated_support_loads_N'][i]));variants={}
            native_presync=p['exact_equilibrium_command'][i]+p['exact_rolling_feedforward'][i]+p['exact_support_command'][i]+p['exact_lqr_command'][i]
            for mode in MODES:
                gain,diag=lookup.lookup(phase,loads,shaft,K[0],mode)
                command=native_presync-(gain-K)@e
                diag.update(gain=gain,presync_command=command,lqr_parts={name:-gain[:,sl]@e[sl] for name,sl in GROUPS.items()},direct_shell_reaction_feedback_roll_Nm=float(c*((gain[1]+gain[2])@e)),gain_discrepancy_from_logged=float(np.max(abs(gain-K))))
                variants[mode]=diag;s=stats[mode]
                s['positive_roll_rows']+=int(diag['combined_direct_roll_coefficient']>1e-9)
                s['positive_roll_rate_rows']+=int(diag['combined_direct_roll_rate_coefficient']>1e-9)
                s['changed_gain_rows']+=int(np.max(abs(gain-K))>1e-10)
                s['max_abs_gain_change']=max(s['max_abs_gain_change'],float(np.max(abs(gain-K))))
                s['max_presync_command_change']=max(s['max_presync_command_change'],float(np.max(abs(command-native_presync))))
            maxclosure=max(maxclosure,variants['native']['gain_discrepancy_from_logged'])
            f=features.get(round(float(t[i]),6)) if case.endswith('_R') else None
            gainstep=float(np.linalg.norm(K-p['exact_feedback_gain'][i-1]))
            row=dict(time_s=t[i],shaft_rad=shaft,shaft_cos=c,phase_rad=phase,phase_cos=np.cos(phase),gain_step_frobenius=gainstep,actual_joint_rates=p['exact_qvel'][i,6:9],raw_joint_references=p['exact_allocation_drive_reference'][i,:3],used_joint_references=p['exact_feedback_reference_qvel'][i,6:9],error=e,truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],applied_preceding=p['exact_previous_applied'][i],requested=p['exact_requested'][i],native_presync=native_presync,transition_delta=p['exact_transition_command_delta'][i],fade_delta=p['exact_fade_command_delta'][i],clip_delta=p['exact_clipping_command_delta'][i],variants=variants,reference_feature=f)
            records.append(row)
            compact.append(dict(case=case,time_s=t[i],shaft_cos=c,phase=phase,gain_step=gainstep,truth_dominant=NAMES[int(np.argmax(row['truth_loads_N']))],inferred_dominant=NAMES[int(np.argmax(row['inferred_loads_N']))],alpha=None if f is None else f['scale'],status=None if f is None else f['status'],native_roll=variants['native']['combined_direct_roll_coefficient'],restricted_roll=variants['restricted']['combined_direct_roll_coefficient'],shaft_only_roll=variants['shaft_only']['combined_direct_roll_coefficient'],native_roll_rate=variants['native']['combined_direct_roll_rate_coefficient'],restricted_roll_rate=variants['restricted']['combined_direct_roll_rate_coefficient']))
        wanted=set(int(np.argmin(abs(t-at))) for at in config['snapshots']);wanted.add(int(indices[np.argmax([r['gain_step_frobenius'] for r in records])]))
        for i,row in zip(indices,records):
            if i in wanted:snapshots.append(row)
        results[case]=dict(window_s=config['window'],row_count=len(indices),native_gain_reconstruction_max_abs=maxclosure,variant_summary=stats,snapshots=snapshots,feature_window=None if not case.endswith('_R') else dict(changed_rows=sum(bool(v['changed']) for v in features.values()),scale_min=min(v['scale'] for v in features.values()),scale_max=max(v['scale'] for v in features.values()),last_changed_before_end=features[max(features)]['last_changed_time_s']))
    banks={name:dict(phases=phases,cos_sign=np.sign(np.cos(phases)),combined_shell_roll=gains[:,1,3]+gains[:,2,3],combined_shell_roll_rate=gains[:,1,12]+gains[:,2,12]) for name,(phases,gains) in supports.items()}
    report=dict(iteration='I96 proposed shadow',scope=reg['scope'],bank=banks,cases=results,limitation='Same-state algebra only. Modified gains would change later errors, loads and sync; shadow commands do not establish stability, trajectory performance, friction authority, or causality.')
    save(out/'report.json',report)
    with (out/'compact.csv').open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(compact[0]));w.writeheader();w.writerows(compact)
    save(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):binding(p) for p in out.rglob('*') if p.is_file()}))
    print(json.dumps(clean({k:{x:v[x] for x in ['native_gain_reconstruction_max_abs','variant_summary','feature_window']} for k,v in results.items()})))


if __name__=='__main__':main()
