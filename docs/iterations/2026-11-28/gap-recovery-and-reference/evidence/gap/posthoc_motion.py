"""Posthoc G posture-offset versus native-target chronology; no new physics."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
CAMPAIGN=BASE/'campaign_stage02'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v
def save(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False);f.write('\n')
def up(quat):
    q=np.asarray(quat,float);q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T
    return np.c_[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]
def angle(a,b):return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)))
def rate(a,t):return np.r_[np.nan,angle(a[1:],a[:-1])/np.diff(t)]


def main():
    paths={label:CAMPAIGN/name for label,name in [('native','eight_p090_N'),('gap','eight_p090_G')]}
    inputs={}
    for label,p in paths.items():
        inner=p/'child/campaign/runs/eight_p090_N'
        for file in [inner/'precision.npz',p/'feature_rows.jsonl',p/'outcome.json']:inputs[str(file.relative_to(ROOT))]=binding(file)
    out=HERE/'posthoc_motion_stage01';out.mkdir(exist_ok=False)
    save(out/'registered_before_arrays.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},inputs=inputs,
        selection='POSTHOC after primaryGgates: maximumactualtilt,maximum50ms3Dacceleration,maximumangularspeed overwhole45s; fixed41–42s,plus40/41/42/45snapshots.',
        purpose='Checkwhether deliveredoffset isstillactive andrawnative desired-up/normal keepsmoving. Chronology,not isolatedforcecause; no retune or newphysics.'))
    data={};rows={}
    for label,p in paths.items():
        assert json.loads((p/'outcome.json').read_text())['integrity_passed']
        with np.load(p/'child/campaign/runs/eight_p090_N/precision.npz',allow_pickle=False) as z:data[label]={k:z[k] for k in z.files}
        rows[label]=[json.loads(line) for line in (p/'feature_rows.jsonl').read_text().splitlines()]
    g,n=data['gap'],data['native'];t=g['time_s'];assert np.array_equal(t,n['time_s'])
    body=up(g['exact_qpos'][:,3:7]);raw=up(np.array([r['raw_native_reference_quat'] for r in rows['gap']]));used=up(g['exact_reference_quat']);native=up(n['exact_reference_quat'])
    offset=np.array([r['feature']['delivered_offset_rad'] for r in rows['gap']]);offsetdeg=np.degrees(np.linalg.norm(offset,axis=1))
    tilt=angle(body,np.tile([0.,0.,1.],(len(t),1)));rawtilt=angle(raw,np.tile([0.,0.,1.],(len(t),1)));usedtilt=angle(used,np.tile([0.,0.,1.],(len(t),1)))
    omega=np.linalg.norm(g['exact_qvel'][:,3:6],axis=1)*180/np.pi
    accel=np.r_[np.full(10,np.nan),np.linalg.norm((g['exact_qvel'][10:,:3]-g['exact_qvel'][:-10,:3])/(t[10:]-t[:-10])[:,None],axis=1)]
    rr,ur,nr=rate(raw,t),rate(used,t),rate(g['exact_estimated_normal'],t)
    indices={name:int(np.nanargmax(signal)) for name,signal in [('maximum_tilt',tilt),('maximum_acceleration_50ms',accel),('maximum_angular_speed',omega)]}
    for x in [40.,41.,42.,45.]:indices[f'fixed{x:g}s']=int(np.argmin(abs(t-x)))
    snap={}
    commands=['exact_lqr_command','exact_support_command','exact_rolling_feedforward','exact_transition_command_delta','exact_clipping_command_delta']
    for name,i in indices.items():
        row=rows['gap'][i];feat=row['feature'];prior=max(0,i-1)
        snap[name]=dict(time_s=t[i],mode=feat['mode'],reason=feat['reason'],delivered_offset_deg=offsetdeg[i],offset_rate_deg_s=np.degrees(np.linalg.norm(feat['offset_rate_rad_s'])),
            actual_tilt_deg=tilt[i],raw_native_target_tilt_deg=rawtilt[i],used_target_tilt_deg=usedtilt[i],raw_native_target_rate_deg_s=rr[i],used_target_rate_deg_s=ur[i],estimated_normal_rate_deg_s=nr[i],
            own_up_error_deg=angle(body[i:i+1],used[i:i+1])[0],raw_up_error_deg=angle(body[i:i+1],raw[i:i+1])[0],saved_native_up_error_deg=angle(body[i:i+1],native[i:i+1])[0],
            angular_speed_deg_s=omega[i],acceleration_50ms_3d_m_s2=accel[i],native_hold_axis=row['estimator']['native_hold_axis'],passed_hold_axis=row['estimator']['passed_hold_axis'],
            actual_pressure_loads_N=g['truth_patch_loads_N'][i],inferred_loads_N=g['exact_estimated_support_loads_N'][i],
            preceding_input=g['exact_previous_applied'][i],preceding_requested=g['exact_requested'][prior],new_command_after_state=g['exact_applied'][i],
            preceding_command_blocks={key:g[key][prior] for key in commands})
    transitions=[]
    for i,row in enumerate(rows['gap']):
        f=row['feature']
        if i==0 or (f['mode'],f['reason'])!=(rows['gap'][i-1]['feature']['mode'],rows['gap'][i-1]['feature']['reason']):transitions.append(dict(time_s=t[i],mode=f['mode'],reason=f['reason'],delivered_offset_deg=offsetdeg[i]))
    mask=(t>=41-1e-8)&(t<=42+1e-8);ids=np.flatnonzero(mask)
    fixed=dict(delivered_offset_max_deg=float(offsetdeg[mask].max()),raw_native_target_rate_peak_deg_s=float(np.nanmax(rr[mask])),raw_native_target_rate_peak_time_s=t[ids[np.nanargmax(rr[mask])]],estimated_normal_rate_peak_deg_s=float(np.nanmax(nr[mask])),actual_angular_peak_deg_s=float(omega[mask].max()),acceleration50ms_peak_m_s2=float(np.nanmax(accel[mask])))
    last=np.flatnonzero(offsetdeg>.01)
    result=dict(iteration='I-95',posthoc=True,transitions=transitions,snapshots=snap,fixed41to42s=fixed,last_offset_above_0p01deg_time_s=None if not len(last) else t[last[-1]],
        limits='Offset/normal/target chronology is not an independent forcepartition. Native target isbranchlocalunmodifiedrule, not unchanged savedbaseline. Newcommand atrowactsafterstate; previousinputandprecedingblocksarelabelled.')
    save(out/'report.json',result);save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}));print(json.dumps(clean(result),indent=2))


if __name__=='__main__':main()
