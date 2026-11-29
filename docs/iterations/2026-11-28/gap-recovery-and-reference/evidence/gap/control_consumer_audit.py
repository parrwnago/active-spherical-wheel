"""Posthoc G normal/target/gain chronology, no policy change or new physics."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,csv
import numpy as np

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
BASE=HERE.parent;CASE=BASE/'campaign_stage02/eight_p090_G'
WINDOWS={'release':[30.8,31.5],'tilt_peak':[38.,38.6],'later_target_motion':[40.8,42.3],'all_post_entry':[27.5,45.]}
GROUPS=dict(position=slice(0,3),attitude=slice(3,6),joint_angle=slice(6,9),body_velocity=slice(9,12),body_angular_velocity=slice(12,15),joint_velocity=slice(15,18))

def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v
def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False);f.write('\n')
def up(q):
    q=np.asarray(q,float);q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.c_[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]
def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))
def rate(a,t):return np.r_[np.nan,angle(a[1:],a[:-1])/np.diff(t)]


def main():
    out=HERE/'control_consumer_stage01';out.mkdir(exist_ok=False)
    precision=CASE/'child/campaign/runs/eight_p090_N/precision.npz';features=CASE/'feature_rows.jsonl'
    sources=[Path(__file__),ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'src/spherical_wheel/contact_sensing.py',ROOT/'src/spherical_wheel/tilt_reference.py']
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),scope='Posthoc G27.5–45s chronology and read-only next-design audit. No physical intervention, parameter search or new causal claim.',windows=WINDOWS,source={str(p.relative_to(ROOT)):bind(p) for p in sources},inputs={str(p.relative_to(ROOT)):bind(p) for p in [precision,features]},selection='For each fixed window retain top three native-target-rate states plus fixed31.19/38.285/41.045/42.13/42.18. Classify every >60deg/s row using existing TiltReference design rate, not a tuned acceptance gate.'))
    with np.load(precision,allow_pickle=False) as z:p={k:z[k] for k in z.files}
    rows=[json.loads(line) for line in features.open()];t=p['time_s'];assert len(rows)==len(t)
    rawup=up([r['raw_native_reference_quat'] for r in rows]);usedup=up(p['exact_reference_quat']);normal=p['exact_estimated_normal']
    raw=np.array([r['estimator']['raw_normal'] if r['estimator']['raw_normal'] is not None else [np.nan]*3 for r in rows]);rim=np.array([r['estimator']['rim_axis'] is not None for r in rows]);hold=np.array([r['estimator']['native_hold_axis'] for r in rows])
    rr=rate(rawup,t);ur=rate(usedup,t);nr=rate(normal,t);rawr=rate(raw,t);ks=np.r_[0.,np.linalg.norm(np.diff(p['exact_feedback_gain'],axis=0).reshape(len(t)-1,-1),axis=1)]
    wanted=set();summary={}
    for name,(lo,hi) in WINDOWS.items():
        ids=np.flatnonzero((t>=lo-1e-8)&(t<=hi+1e-8));top=ids[np.argsort(rr[ids])[-3:]];wanted.update(top.tolist())
        fast=ids[rr[ids]>60.];transitions=ids[rim[ids]!=rim[np.maximum(ids-1,0)]]
        summary[name]=dict(window_s=[lo,hi],native_target_rate_peak_deg_s=rr[ids].max(),normal_rate_peak_deg_s=nr[ids].max(),gain_step_peak=float(ks[ids].max()),target_above60_rows=len(fast),above60_with_rim=sum(rim[fast]),above60_with_hold=sum(hold[fast]),above60_on_rim_mode_transition=sum(rim[fast]!=rim[np.maximum(fast-1,0)]),rim_mode_transitions=len(transitions),rim_mode_transition_times_s=t[transitions],hold_rows=int(hold[ids].sum()))
    wanted.update(int(np.argmin(abs(t-x))) for x in [31.19,38.285,41.045,42.13,42.18])
    snapshots=[]
    for i in sorted(wanted):
        row=rows[i];before=np.asarray(row['estimator']['normal_before']);axis=row['estimator']['rim_axis'];K=p['exact_feedback_gain'][i];e=p['exact_error'][i]
        snapshots.append(dict(time_s=t[i],raw_target_rate_deg_s=rr[i],used_target_rate_deg_s=ur[i],estimated_normal_rate_deg_s=nr[i],raw_normal_rate_deg_s=rawr[i],raw_normal=raw[i],normal_before=before,normal_after=normal[i],rim_axis=axis,hold=bool(hold[i]),previous_rim=bool(rim[i-1]),nominal_normal_tau_s=.2 if rim[i] else .02,nominal_filter_blend=.005/((.2 if rim[i] else .02)+.005),axis_offset_before_m=None if axis is None else .12*abs(np.asarray(axis)@before),feature_mode=row['feature']['mode'],offset_deg=np.degrees(np.linalg.norm(row['feature']['delivered_offset_rad'])),inferred_loads_N=p['exact_estimated_support_loads_N'][i],truth_loads_N=p['truth_patch_loads_N'][i],gain_step_frobenius=ks[i],shaft_cos=np.cos(p['exact_qpos'][i,7]),combined_shell_roll=np.cos(p['exact_qpos'][i,7])*(K[1,3]+K[2,3]),lqr_parts={name:-K[:,sl]@e[sl] for name,sl in GROUPS.items()},command_parts={key:p[key][i] for key in ['exact_lqr_command','exact_support_command','exact_rolling_feedforward','exact_transition_command_delta','exact_clipping_command_delta']},command_part_step={key:p[key][i]-p[key][i-1] for key in ['exact_lqr_command','exact_support_command','exact_rolling_feedforward','exact_transition_command_delta','exact_clipping_command_delta']},preceding_applied=p['exact_previous_applied'][i],new_requested=p['exact_requested'][i],reference_acceleration=p['exact_reference_acceleration_m_s2'][i]))
    save(out/'report.json',dict(iteration='I95 posthoc next-gap-design audit',windows=summary,snapshots=snapshots,limits='Current row commands act after its state. Term differences depend on changed state/gain and are not causal effect percentages. No ground-normal truth is logged here; intrinsic equivalent-contact normal is not a terrain map.'))
    with (out/'signals.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['time_s','raw_target_rate_deg_s','used_target_rate_deg_s','normal_rate_deg_s','raw_normal_rate_deg_s','rim','hold','gain_step'])
        for i in np.flatnonzero((t>=27.5-1e-8)&(t<=45.+1e-8)):w.writerow([t[i],rr[i],ur[i],nr[i],rawr[i],int(rim[i]),int(hold[i]),ks[i]])
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean(summary)))


if __name__=='__main__':main()
