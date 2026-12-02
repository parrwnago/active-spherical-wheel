"""Synthetic classification checks only; no simulator or recovery evidence."""
import importlib.util
import json
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location("analysis",HERE/"executed_analyze-recovery-region.py")
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

def fixture(n=2001):
    t=np.arange(n)*.005
    q=np.zeros((n,10));q[:,2]=.12;q[:,3]=1.
    v=np.zeros((n,9))
    return dict(time_s=t,qpos=q,qvel=v,balance_failed=np.zeros(n,bool),
                tilt_rad=np.zeros(n),reference_xy=np.zeros((n,2)),
                applied=np.zeros((n,5)),input_bounds=np.array([1.5,.6,.6,.6,.6]),
                command_held_after_row=np.r_[np.ones(n-1,bool),False])

checks=[]
raw=fixture()
out=module.reduce_record({},dict(outcome="settled",horizon_s=10.),raw)
assert out['outcome']=='settled' and out['final_window_rows']==401
checks.append('complete401row_finalwindow')
raw=fixture();raw['qpos'][-1,0]=.02
out=module.reduce_record({},dict(outcome="upright_unsettled",horizon_s=10.),raw)
assert out['outcome']=='upright_unsettled' and not out['criteria']['goal_distance_m']
checks.append('exact_goal_limit_is_not_strict_pass')
raw=fixture();raw['qvel'][-1,5]=.051
out=module.reduce_record({},dict(outcome="upright_unsettled",horizon_s=10.),raw)
assert out['outcome']=='upright_unsettled' and not out['criteria']['angular_speed_rad_s']
checks.append('late_rotation_failure_not_hidden_by_average')
raw=fixture(201);raw['balance_failed'][-1]=True
out=module.reduce_record({},dict(outcome="fallen",horizon_s=10.),raw)
assert out['outcome']=='fallen' and out['fall_time_s']==1.
checks.append('physical_fall_before_finalwindow')
raw=fixture(201)
out=module.reduce_record({},dict(outcome="invalid_incomplete",horizon_s=10.),raw)
assert out['outcome']=='invalid_incomplete'
checks.append('short_recording_without_fall_not_success')
raw=fixture(201);angle=np.deg2rad(71);raw['qpos'][-1,3:7]=[np.cos(angle/2),np.sin(angle/2),0,0];raw['tilt_rad'][-1]=angle
out=module.reduce_record({},dict(outcome="fallen",horizon_s=10.),raw)
assert out['outcome']=='fallen' and out['tilt_70deg_stop_reached'] and not out['physical_body_contact_detected']
checks.append('declared_tilt_stop_distinguished_from_body_contact')
raw=fixture();raw['time_s'][100]+=.001
try: module.reduce_record({},dict(outcome="settled",horizon_s=10.),raw)
except ValueError: checks.append('nonuniform_clock_rejected')
else: raise AssertionError('clock mismatch was accepted')
(HERE/'report.json').write_text(json.dumps({'status':'pass','scope':'Synthetic classifier fixtures; zero simulator episodes and no recovery evidence','checks':checks},indent=2)+'\n')
print(json.dumps({'status':'pass','synthetic_checks':len(checks)}))
