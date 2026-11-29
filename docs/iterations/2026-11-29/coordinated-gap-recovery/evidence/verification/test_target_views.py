"""Separate critical contract: moving a target cannot erase raw final-up failure."""
from pathlib import Path
import importlib.util,json
import numpy as np

spec=importlib.util.spec_from_file_location('i99_target_view_test',Path(__file__).with_name('verify.py'))
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)


def test_used_target_stop_can_pass_while_raw_native_stop_fails():
    t=np.arange(26601)*.005;p=dict(time_s=t);zeros=np.zeros(len(t))
    s={k:zeros.copy() for k in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']}
    s['raw_native_up_error_deg']=np.full(len(t),3.)
    summary=dict(completed=True,failure=None);definitions=json.loads(v.I91DEFS.read_text())
    used=v.strict(p,s,summary,definitions);raw=v.strict(p,s,summary,definitions,True)
    assert used['performance_passed'] and used['settling']['required_settling_passed']
    assert not raw['performance_passed'] and not raw['settling']['position_speed_balance_passed']
    assert raw['settling']['total_angular_rotation_passed']
