"""Post-hoc descriptive chronology, registered before its own reductions.

Times follow extrema identified by the fixed-window audit, not preregistered new
physical experiments. This reads recorded arrays only.
"""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,importlib.util
import numpy as np
OUT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('audit',OUT/'audit.py');a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)

def register():
    a.write(OUT/'supplement_registered_before_reduction.json',dict(utc=datetime.now(timezone.utc).isoformat(),source_sha256=a.sha(__file__),base_registration_sha256=a.sha(OUT/'registered_before_reduction.json'),prior_report_sha256=a.sha(OUT/'report.json'),selection='Post-hoc followup of fixed16–25s audit extrema, exact shared-prefix comparison, pressure-family transitions, and command ledger at large request rows.',times_s=[18.94,19.395,19.73,20.2,20.3,20.47,20.585,20.685,21.,21.83,22.4]))
def intervals(mask,t,minimum=0.):
    changes=np.diff(np.r_[False,mask,False].astype(int));starts=np.flatnonzero(changes==1);ends=np.flatnonzero(changes==-1)
    return [dict(first_row=int(s),last_row=int(e-1),start_s=float(t[s]),last_sample_s=float(t[e-1]),duration_s=float((e-s)*.005)) for s,e in zip(starts,ends) if (e-s)*.005>=minimum]
def run():
    a.verify();reg=json.loads((OUT/'supplement_registered_before_reduction.json').read_text());assert reg['source_sha256']==a.sha(__file__)
    primary=json.loads((OUT/'report.json').read_text());assert a.sha(OUT/'report.json')==reg['prior_report_sha256']
    result={};times=[18.94,19.395,19.73,20.2,20.3,20.47,20.585,20.685,21.,21.83,22.4]
    for case in a.CASES:
        d=a.load(a.casepath(case)/'precision.npz');old=a.load(a.OLD/'campaign/runs'/case/'precision.npz');t=d['time_s'];sel=(t>=16-1e-8)&(t<=25+1e-8);truth=d['truth_patch_loads_N'];infer=d['exact_estimated_support_loads_N'];tp=truth.argmax(axis=1);ip=infer.argmax(axis=1)
        snapshots=[]
        for time in times:
            k=int(np.argmin(abs(t-time)));s=dict(time_s=t[k],truth_loads_N=truth[k],inferred_loads_N=infer[k],previous_input=d['exact_previous_applied'][k],emitted_command=d['exact_applied'][k],requested_command=d['exact_requested'][k],raw_drive_reference=d['exact_allocation_drive_reference'][k],feedback_reference_qvel=d['exact_feedback_reference_qvel'][k],actual_qvel=d['exact_qvel'][k],error=d['exact_error'][k],gain=d['exact_feedback_gain'][k],sync_weights=d['exact_sync_weights'][k],point_error_mm=1000*np.linalg.norm(d['exact_estimated_contact_point_m'][k]-d['truth_equivalent_point_m'][k]))
            s['emitted_command_blocks']={key:d[key][k] for key in ['exact_lqr_command','exact_rolling_feedforward','exact_support_command','exact_equilibrium_command','exact_transition_command_delta','exact_fade_command_delta','exact_clipping_command_delta']}
            s['emitted_lqr_error_parts']={name:-d['exact_feedback_gain'][k,:,sl]@d['exact_error'][k,sl] for name,sl in [('position',slice(0,3)),('orientation',slice(3,6)),('joint_angle',slice(6,9)),('translation_velocity',slice(9,12)),('body_angular_velocity',slice(12,15)),('joint_velocity',slice(15,18))]}
            snapshots.append(s)
        differs=np.any(d['exact_applied']!=old['exact_applied'],axis=1);changedloaded=differs&((truth[:,2:].sum(axis=1)>0)|(old['truth_patch_loads_N'][:,2:].sum(axis=1)>0))
        result[case]=dict(snapshots=snapshots,truth_belt_B_positive_intervals=intervals(sel&(truth[:,3]>0),t),inferred_belt_B_positive_intervals=intervals(sel&(infer[:,3]>0),t),truth_dominant_intervals={a.FAMILIES[j]:intervals(sel&(tp==j)&(truth.sum(axis=1)>0),t,.025) for j in range(4)},dominant_disagreement_intervals=intervals(sel&(tp!=ip)&(truth.sum(axis=1)>0)&(infer.sum(axis=1)>0),t),current_vs_old_different_emitted_command_rows=int(differs.sum()),current_vs_old_changed_emitted_and_any_positive_belt_pressure_rows=int(changedloaded.sum()),changed_emitted_and_belt_loaded_intervals=intervals(changedloaded,t))
    a.write(OUT/'supplement_report.json',result)
    print(json.dumps(a.safe({case:{'different_cmd_rows':r['current_vs_old_different_emitted_command_rows'],'changed_cmd_belt_pressure_rows':r['current_vs_old_changed_emitted_and_any_positive_belt_pressure_rows'],'truth_B_intervals':r['truth_belt_B_positive_intervals'],'disagreement_intervals':r['dominant_disagreement_intervals']} for case,r in result.items()})),flush=True)
if __name__=='__main__':
    import sys
    if '--register' in sys.argv:register()
    if '--run' in sys.argv:run()
