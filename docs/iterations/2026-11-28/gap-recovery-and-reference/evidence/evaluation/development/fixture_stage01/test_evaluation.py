"""I95 metric-schema and sampled-duration contracts, not simulations."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import json
import numpy as np

P=Path(__file__).resolve().parent/'evaluate.py';spec=importlib.util.spec_from_file_location('_i95_eval_contracts',P);e=importlib.util.module_from_spec(spec);spec.loader.exec_module(e)


def test_sampled_span_is_not_sample_occupancy():
    t=np.arange(5)*.005;s=e.sampled_spans(t,np.array([False,True,True,False,True]))
    assert len(s)==2 and s[0]['sample_count']==2 and s[0]['span_s']==.005
    assert s[1]['span_s']==0.


def test_legacy_strict_tuple_and_performance_checks_schema():
    t=np.array([0.,22.5,45.]);n=len(t);q=np.zeros((n,10));q[:,3]=1.
    raw=dict(time_s=t,exact_qpos=q,exact_qvel=np.zeros((n,9)),exact_reference_velocity_m_s=np.zeros((n,2)),exact_reference_quat=q[:,3:7])
    rows=[dict(time_s=x,raw_native_reference_quat=[1,0,0,0],variant='N') for x in t]
    keys=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s']
    legacy=SimpleNamespace(rotation=lambda quats:np.broadcast_to(np.eye(3),(len(quats),3,3)))
    core=SimpleNamespace(legacy=legacy,signals=lambda p,r:dict(time_s=t,**{k:np.zeros(n) for k in keys}),
        command_metrics=lambda p:dict(own=dict(clipped_any_seconds=0.)),
        summarize=lambda *args:({'performance_checks':[dict(name='fixture',passed=True)]},{}))
    defs=json.loads(e.DEFS.read_text());summary,s=e.summarize(raw,rows,'straight',raw,core,defs,{})
    assert summary['I91_strict_full_route']['performance_checks'][0]['passed']
    assert all(check['passed'] for check in e.gates('reference',summary,summary,defs))
