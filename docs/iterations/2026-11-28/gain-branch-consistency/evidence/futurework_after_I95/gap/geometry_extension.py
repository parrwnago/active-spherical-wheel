"""Additional registered geometry-only check of a possible rim-filter extension."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib
import numpy as np

HERE=Path(__file__).resolve().parent;BASE=HERE.parent;ROOT=HERE.parents[2]
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def main():
    out=HERE/'geometry_extension_stage01';out.mkdir(exist_ok=False)
    path=BASE/'campaign_stage02/eight_p090_G/child/campaign/runs/eight_p090_N/precision.npz'
    feature=BASE/'campaign_stage02/eight_p090_G/feature_rows.jsonl'
    (out/'registered_before_arrays.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p):bind(p) for p in [path,feature]},selection='Fixed previously identified31.675/38.285/40.845/41.045/42.13/42.18 plus40.8–42.3 min/max. Carrier axis from measured fork quaternion and shaft. No proposed policy or hysteresis value chosen.'),indent=2)+'\n')
    with np.load(path,allow_pickle=False) as z:q=z['exact_qpos'];t=z['time_s']
    rows=[json.loads(line) for line in feature.open()];normal=np.array([r['estimator']['normal_before'] for r in rows])
    quat=q[:,3:7];w,x,y,z=quat.T
    R=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]).transpose(2,0,1)
    axis=np.einsum('nij,nj->ni',R,np.c_[np.cos(q[:,7]),np.zeros(len(t)),-np.sin(q[:,7])])
    offset=.12*np.abs(np.sum(axis*normal,axis=1));mask=(t>=40.8-1e-8)&(t<=42.3+1e-8)
    snapshots=[]
    for at in [31.675,38.285,40.845,41.045,42.13,42.18]:
        i=int(np.argmin(abs(t-at)));snapshots.append(dict(time_s=float(t[i]),radius_axis_dot_normal_m=float(offset[i]),native_band_m=.012,excess_m=float(offset[i]-.012),rim_axis_present=rows[i]['estimator']['rim_axis'] is not None))
    report=dict(snapshots=snapshots,later_window_min_m=float(offset[mask].min()),later_window_max_m=float(offset[mask].max()),limitation='Estimator-normal geometry is the native rim classifier; it is not independent proof of actual terrain-normal slope or physical rim contact.')
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))


if __name__=='__main__':main()
