"""Action-only replay of fixed I95 gap policy on already-known I94 native states.

This does not predict a changed physical trajectory or tune policy parameters.
"""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np
from spherical_wheel.gap_recovery import GapRecovery,apply_world_lean

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
INPUT=ROOT/'results/gap_hold_probe_20261128/campaign/native45_stage01/child/campaign/runs/eight_p090_N/precision.npz'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,value):
    with p.open('x') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')


def main():
    out=HERE/'known_baseline_action_stage01';out.mkdir(exist_ok=False)
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),
        source={str(p.relative_to(ROOT)):binding(p) for p in [Path(__file__).resolve(),ROOT/'src/spherical_wheel/gap_recovery.py']},
        inputs={str(INPUT.relative_to(ROOT)):binding(INPUT)},
        scope='Action-only replay of previously known I94 native45s. Fixedsettings, no tuning, no newphysics or changedtrajectory claim.'))
    with np.load(INPUT,allow_pickle=False) as z:p={k:z[k] for k in ['time_s','exact_qpos','exact_qvel','exact_reference_velocity_m_s','exact_estimated_support_loads_N','exact_estimated_normal','exact_requested','exact_input_bounds','exact_reference_quat']}
    c=GapRecovery(1.86*9.81,.12,.01);rows=[];previous=None
    for i,t in enumerate(p['time_s']):
        q=p['exact_qpos'][i];w,x,y,z=q[3:7];R=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
        shaft=q[7];axis=R@np.array([np.cos(shaft),0.,-np.sin(shaft)])
        saturated=False if previous is None else bool(np.any(abs(previous)>=.95*p['exact_input_bounds'][i]))
        r=c.update(t,p['exact_reference_velocity_m_s'][i],p['exact_qvel'][i,:2],p['exact_estimated_support_loads_N'][i],axis,p['exact_estimated_normal'][i],R[:,2],np.linalg.norm(p['exact_qvel'][i,3:6]),saturated)
        used,offset,scale=apply_world_lean(p['exact_reference_quat'][i],r['offset_rad'],np.radians(c.settings.maximum_reference_tilt_deg))
        rows.append(dict(time_s=float(t),mode=r['mode'],reason=r['reason'],selected_rim=r['selected_rim'],offset_deg=float(np.degrees(np.linalg.norm(offset))),projection_scale=float(scale)))
        previous=p['exact_requested'][i]
    changes=[r for i,r in enumerate(rows) if i==0 or (r['mode'],r['reason'])!=(rows[i-1]['mode'],rows[i-1]['reason'])]
    report=dict(action_only=True,no_trajectory_prediction=True,transitions=changes,
        maximum_delivered_offset_deg=max(r['offset_deg'] for r in rows),first_nonzero_offset_s=next((r['time_s'] for r in rows if r['offset_deg']>1e-12),None))
    save(out/'report.json',report);print(json.dumps(report,indent=2))


if __name__=='__main__':main()
