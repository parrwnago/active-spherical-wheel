"""Registered posthoc H goal-mode chronology; no new policy or physics."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
TIMES=[123.,123.1,123.5,124.,125.,127.,129.,131.,132.,133.]
NAMES=['shell_A','shell_B','belt_A','belt_B']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    return x
def save(p,x):
    with p.open('x') as f:json.dump(clean(x),f,indent=2,allow_nan=False);f.write('\n')
def up(q):
    q=np.asarray(q);q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.c_[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]
def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))
def rate(a,t):return np.r_[np.nan,angle(a[1:],a[:-1])/np.diff(t)]


def main():
    out=HERE/'goal_posthoc_stage01';out.mkdir(exist_ok=False);paths={}
    for arm in ['N','H']:
        outer=BASE/'campaign'/f'eight_p090_{arm}';paths[arm]=dict(precision=outer/'child/campaign/runs/eight_p090_N/precision.npz',features=outer/'feature_rows.jsonl')
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),posthoc=True,source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for g in paths.values() for p in g.values()},selection=dict(window_s=[123,133],snapshots_s=TIMES,extra_extrema=['raw/control normal angle','support-change norm','total angular speed','XY speed'],trigger_checks='First post-G-latch nonshift row desiredspeed<=.005 vs desiredspeed/acceleration<=1e-12. No release implemented.'),scope='Posthoc chronology of persistent control-normal conditioning; not force/power causation or a candidate outcome.'))
    result={}
    for arm,g in paths.items():
        with np.load(g['precision'],allow_pickle=False) as z:p={k:z[k] for k in z.files}
        t=p['time_s'];body=up(p['exact_qpos'][:,3:7]);used=up(p['exact_reference_quat']);rawq=np.zeros((len(t),4));control=p['exact_estimated_normal'].copy();rawsupport=p['exact_support_command'].copy();modes=['native']*len(t);offset=np.zeros(len(t));active=np.zeros(len(t),bool)
        for i,line in enumerate(g['features'].open()):
            row=json.loads(line);rawq[i]=row['raw_native_reference_quat']
            if arm=='H':
                d=row['feature'];control[i]=d['control_normal'];rawsupport[i]=d['raw_native_support_command'];modes[i]=d['mode'];offset[i]=np.degrees(np.linalg.norm(d['delivered_offset_rad']));active[i]=d['normal_conditioner']['active']
        rawup=up(rawq);rawnormal=p['exact_estimated_normal'];gap=angle(rawnormal,control);nr=rate(rawnormal,t);cr=rate(control,t);ur=rate(used,t);rr=rate(rawup,t)
        usederr=angle(body,used);rawerr=angle(body,rawup);supportdelta=p['exact_support_command']-rawsupport;omega=np.linalg.norm(p['exact_qvel'][:,3:6],axis=1);speed=np.linalg.norm(p['exact_qvel'][:,:2],axis=1)
        desired=np.linalg.norm(p['exact_reference_velocity_m_s'],axis=1);accel=np.linalg.norm(p['exact_reference_acceleration_m_s2'],axis=1)
        mask=(t>=123-1e-8)&(t<=133+1e-8);ids=np.flatnonzero(mask);wanted={int(np.argmin(abs(t-at))) for at in TIMES}
        for signal in [gap,np.linalg.norm(supportdelta,axis=1),omega,speed]:wanted.add(int(ids[np.argmax(signal[ids])]))
        snapshots=[]
        for i in sorted(wanted):
            snapshots.append(dict(time_s=t[i],mode=modes[i],conditioner_active=active[i],G_delivered_offset_deg=offset[i],desired_speed_m_s=desired[i],desired_acceleration_m_s2=accel[i],raw_control_angle_deg=gap[i],raw_normal_rate_deg_s=nr[i],control_normal_rate_deg_s=cr[i],raw_target_rate_deg_s=rr[i],used_target_rate_deg_s=ur[i],used_up_error_deg=usederr[i],raw_native_up_error_deg=rawerr[i],XY_speed_m_s=speed[i],body_angular_velocity_rad_s=p['exact_qvel'][i,3:6],total_angular_speed_rad_s=omega[i],raw_support_command=rawsupport[i],used_support_command=p['exact_support_command'][i],support_conditioning_delta=supportdelta[i],preceding_applied=p['exact_previous_applied'][i],new_requested=p['exact_requested'][i],new_applied=p['exact_applied'][i],actual_pressure_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],actual_dominant=NAMES[int(np.argmax(p['truth_patch_loads_N'][i]))],inferred_dominant=NAMES[int(np.argmax(p['exact_estimated_support_loads_N'][i]))]))
        eligible=active&np.array([x!='shift' for x in modes])
        low=np.flatnonzero(eligible&(desired<=.005));zero=np.flatnonzero(eligible&(desired<=1e-12)&(accel<=1e-12))
        report=dict(goal_window_s=[123,133],conditioner_active_rows=int(active[mask].sum()),offset_peak_deg=float(offset[mask].max()),mode_counts={name:sum(modes[i]==name for i in ids) for name in set(modes[i] for i in ids)},raw_control_angle_peak_deg=float(gap[mask].max()),raw_normal_rate_peak_deg_s=float(np.nanmax(nr[mask])),control_normal_rate_peak_deg_s=float(np.nanmax(cr[mask])),raw_target_rate_peak_deg_s=float(np.nanmax(rr[mask])),used_target_rate_peak_deg_s=float(np.nanmax(ur[mask])),support_conditioning_delta_peak_abs=np.max(abs(supportdelta[mask]),axis=0),first_postlatch_nonshift_low_speed_s=None if not len(low) else float(t[low[0]]),first_postlatch_nonshift_zero_velocity_acceleration_s=None if not len(zero) else float(t[zero[0]]),snapshots=snapshots)
        result[arm]=report
    save(out/'report.json',dict(iteration='I-99',posthoc=True,arms=result,qualification='A continuing reference/support discrepancy at zero desired motion makes a rest-mode release a testable hypothesis. It does not establish that the filter alone causes actual rotation or injects mechanical energy; histories and contact modes differ.'))
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean({k:{name:x for name,x in v.items() if name!='snapshots'} for k,v in result.items()})))


if __name__=='__main__':main()
