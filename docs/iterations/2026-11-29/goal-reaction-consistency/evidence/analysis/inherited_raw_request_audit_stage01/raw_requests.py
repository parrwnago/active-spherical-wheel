"""Posthoc held-input request peaks; no controller or simulator changes."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib,json
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
P=ROOT/'results/goal_reaction_consistency_20261129/campaign/eight_p090_L/child/campaign/runs/eight_p090_N/precision.npz'
OUT=HERE/'raw_requests_stage01'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
OUT.mkdir(exist_ok=False)
(OUT/'registered_before_arrays.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),input=bind(P),qualification='Posthoc L request/actuation timing audit after primary outcome; no new physical run or causal force partition.'),indent=2)+'\n')
with np.load(P,allow_pickle=False) as z:
    t=z['time_s'];held=z['command_held_after_row'].astype(bool)
    requested=z['exact_requested'];applied=z['exact_applied'];bounds=z['exact_input_bounds']
    rows=[]
    names=['shaft','shell_A','shell_B','belt_A','belt_B']
    for j,name in enumerate(names):
        ids=np.flatnonzero(held);i=int(ids[np.argmax(abs(requested[ids,j]))])
        components={k:float(z['exact_'+k][i,j]) for k in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta']}
        rows.append(dict(channel=name,unit='Nm' if j<3 else 'm/s',time_s=float(t[i]),before_planned_stop=bool(t[i]<123.),requested=float(requested[i,j]),applied=float(applied[i,j]),bound=float(bounds[i,j]),components=components,joint_measured_rad_s=z['exact_qvel'][i,6:9].tolist(),joint_feedback_reference_rad_s=z['exact_feedback_reference_qvel'][i,6:9].tolist()))
    clipped=np.any(abs(requested-applied)>1e-12,axis=1)&held
    report=dict(qualification='New goal policy begins123.255s; pregoal peaks inherit H/K moving history. Actual input always remains clipped. This records requests, not delivered motor force or a closed-loop stability rating.',held_peak_rows=rows,clipped_held_seconds=float(clipped.sum()*.005),goal_clipped_held_seconds=float((clipped&(t>=123.-1e-8)).sum()*.005),applied_bounds_verified=bool((abs(applied[held])<=bounds[held]+1e-12).all()))
(OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
