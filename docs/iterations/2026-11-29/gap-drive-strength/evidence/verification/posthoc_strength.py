"""Posthoc N/E29s/30s state and dependent command decomposition, no physics."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
TIMES=[29.,30.]
GROUPS=dict(position=slice(0,3),attitude=slice(3,6),joint_angle=slice(6,9),body_velocity=slice(9,12),body_angular_velocity=slice(12,15),joint_velocity=slice(15,18))
def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
    if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    return v
def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False);f.write('\n')


def main():
    out=HERE/'posthoc_strength_stage01';out.mkdir(exist_ok=False)
    paths={}
    for arm in ['N','E']:
        outer=BASE/'campaign'/f'eight_p090_{arm}';paths[arm]=dict(precision=outer/'child/campaign/runs/eight_p090_N/precision.npz',features=outer/'feature_rows.jsonl')
    save(out/'registered_before_arrays.json',dict(iteration='I-97',posthoc=True,utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p.relative_to(ROOT)):binding(p) for g in paths.values() for p in g.values()},selection=dict(times_s=TIMES,preceding_command_offsets_s=-.005),scope='Posthoc explanation of delivered conservative pulse; no policy, gate, amplitude tuning or force-level causal partition. Same-clock branch differences include different physical histories. Current new command acts after saved state.'))
    p={};features={}
    for arm,g in paths.items():
        with np.load(g['precision'],allow_pickle=False) as z:p[arm]={k:z[k] for k in z.files}
        features[arm]={}
        with g['features'].open() as f:
            for line in f:
                row=json.loads(line)
                if any(abs(row['time_s']-at)<1e-8 or abs(row['time_s']-(at-.005))<1e-8 for at in TIMES):features[arm][round(row['time_s'],6)]=row
    results=[]
    for at in TIMES:
        states={}
        for arm,data in p.items():
            i=int(np.argmin(abs(data['time_s']-at)));assert abs(data['time_s'][i]-at)<1e-8
            row=features[arm][round(at,6)];previous=features[arm][round(at-.005,6)]
            K=data['exact_feedback_gain'][i];e=data['exact_error'][i]
            parts={name:-K[:,sl]@e[sl] for name,sl in GROUPS.items()}
            native=sum(data[k][i] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command'])
            extra=np.asarray(row['feature']['extra_presync_command']) if arm=='E' else np.zeros(5)
            states[arm]=dict(time_s=data['time_s'][i],xy_m=data['exact_qpos'][i,:2],body_velocity_m_s=data['exact_qvel'][i,:3],body_angular_velocity_rad_s=data['exact_qvel'][i,3:6],joint_angles_rad=data['exact_qpos'][i,7:10],joint_rates_rad_s=data['exact_qvel'][i,6:9],joint_reference_rad_s=data['exact_feedback_reference_qvel'][i,6:9],inferred_loads_N=data['exact_estimated_support_loads_N'][i],actual_pressure_loads_N=data['truth_patch_loads_N'][i],normal=data['exact_estimated_normal'][i],native_hold_axis=row['estimator']['native_hold_axis'],passed_hold_axis=row['estimator']['passed_hold_axis'],native_presync_command=native,new_extra_presync_command=extra,preceding_extra_presync_command=np.asarray(previous['feature']['extra_presync_command']) if arm=='E' else np.zeros(5),new_requested=data['exact_requested'][i],new_applied=data['exact_applied'][i],preceding_applied=data['exact_previous_applied'][i],support_command=data['exact_support_command'][i],lqr_command=data['exact_lqr_command'][i],lqr_parts=parts)
        a,b=states['N'],states['E'];difference={key:np.asarray(b[key])-np.asarray(a[key]) for key in ['xy_m','body_velocity_m_s','body_angular_velocity_rad_s','joint_rates_rad_s','joint_angles_rad','joint_reference_rad_s','native_presync_command','new_applied','preceding_applied','support_command','lqr_command','actual_pressure_loads_N']}
        difference['lqr_parts']={name:b['lqr_parts'][name]-a['lqr_parts'][name] for name in GROUPS}
        results.append(dict(time_s=at,arms=states,E_minus_N=difference,interpretation='Native feedback differences are dependent responses to changed state/reference/estimation history. Their cancellation of E is bookkeeping evidence, not independent causal-force percentages.'))
    save(out/'report.json',dict(iteration='I-97',posthoc=True,snapshots=results))
    save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()})
    print(json.dumps(clean([{ 'time_s':s['time_s'],'N_joint_rates':s['arms']['N']['joint_rates_rad_s'],'E_joint_rates':s['arms']['E']['joint_rates_rad_s'],'E_extra':s['arms']['E']['new_extra_presync_command'],'native_command_delta':s['E_minus_N']['native_presync_command'],'applied_delta':s['E_minus_N']['new_applied'],'body_velocity_delta':s['E_minus_N']['body_velocity_m_s'],'xy_delta':s['E_minus_N']['xy_m'],'support_delta':s['E_minus_N']['support_command'],'attitude_delta':s['E_minus_N']['lqr_parts']['attitude'],'body_angular_delta':s['E_minus_N']['lqr_parts']['body_angular_velocity']} for s in results])))


if __name__=='__main__':main()
