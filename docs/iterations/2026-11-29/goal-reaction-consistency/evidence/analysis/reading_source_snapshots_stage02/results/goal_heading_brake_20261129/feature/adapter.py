"""K = exact frozen H plus an explicitly separate goal-heading torque."""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json,copy
import numpy as np
import mujoco
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
h=module(ROOT/'results/gap_coordinated_recovery_20261129/feature/adapter.py','i104_exact_H');b=module(HERE/'brake.py','i104_brake')
class FeatureAdapter(h.FeatureAdapter):
    def __init__(self,controller):
        super().__init__(controller);self.brake_settings=json.loads((HERE/'settings.json').read_text());self.brake=b.GoalHeadingBrake(self.brake_settings);self.heading_pending=None
    def reset(self):super().reset();self.brake.reset();self.heading_pending=None
    @contextmanager
    def command_context(self,velocity):
        c=self.controller;reference=c.reference_attitude;native_heading=c._heading_torque;seen=False;acceleration=None;calls=0
        native_target=float(c.heading_reference)
        def observe_plan(normal,accel):
            nonlocal seen,acceleration
            if not seen:seen=True;acceleration=np.asarray(accel).copy()
            return reference(normal,accel)
        def heading(yaw):
            nonlocal calls
            calls+=1
            if calls!=1 or not seen or self.pending is None:raise AssertionError('One goal heading call after original feedback')
            native,error=native_heading(yaw);native=np.asarray(native).copy();np.testing.assert_array_equal(native,np.zeros(5))
            w=np.empty(6);mujoco.mj_objectVelocity(c.plant.model,c.plant.data,mujoco.mjtObj.mjOBJ_BODY,c.plant.fork_id,w,0)
            vertical=float(c.plant.data.xmat[c.carrier_id].reshape(3,3)[2,0]);loads=np.zeros(4) if c._held is None else np.array([c._held['loads'][name] for name in ['shell_A','shell_B','belt_A','belt_B']])
            d=self.brake.update(c.plant.data.time,self.filter.active,velocity,acceleration,self.G.recovery.mode,yaw,w[2],vertical,loads)
            used=native+d['goal_heading_command'];self.heading_pending=dict(goal_brake=d,native_heading_command=native,goal_heading_command=d['goal_heading_command'].copy(),used_heading_command=used.copy(),native_heading_reference_rad=native_target,native_heading_error_rad=float(error),actual_heading_error_rad=float(d['error_rad']) if d['ramp']>0 else float(error),original_heading_calls=1,additional_body_velocity_reads=1)
            assert float(c.heading_reference)==native_target
            return used,self.heading_pending['actual_heading_error_rad']
        with patch.object(c,'reference_attitude',observe_plan),patch.object(c,'_heading_torque',heading):
            with super().command_context(velocity):yield
        if calls!=1:raise AssertionError('One native heading consumer required')
    def finish(self,info):
        d=super().finish(info)
        if self.heading_pending is None:raise AssertionError('Heading ledger required')
        d.update(copy.deepcopy(self.heading_pending));info['gap_recovery']=d;info['declared_goal_heading_allowed']=bool(d['goal_brake']['latched'] and d['goal_brake']['eligible']);return d
    def validate(self,info,xy,acceleration,d):
        result=super().validate(info,xy,acceleration,d);g=d['goal_brake'];c=self.controller
        np.testing.assert_array_equal(g['planned_acceleration'],acceleration);np.testing.assert_array_equal(d['native_heading_command'],np.zeros(5));assert float(c.heading_reference)==d['native_heading_reference_rad']
        torque,expected=b.heading_torque(g['yaw_rad'],g['target_heading_rad'],g['world_z_rate_rad_s'],g['axis_vertical'],g['inferred_loads_N'],self.brake_settings)
        for key in ['eligible','free_shell_indices','total_torque_limit_Nm','error_rad','error_used_rad','wanted_yaw_reaction_Nm']:assert g[key]==expected[key],key
        np.testing.assert_array_equal(d['goal_heading_command'],torque*g['ramp']);np.testing.assert_allclose(info['heading_command'],d['used_heading_command'],atol=1e-12,rtol=0)
        if 'heading_error_rad' in info:assert info['heading_error_rad']==d['actual_heading_error_rad']
        np.testing.assert_array_equal(g['inferred_loads_N'],np.zeros(4) if c._held is None else np.array([c._held['loads'][name] for name in ['shell_A','shell_B','belt_A','belt_B']]))
        assert g['axis_vertical']==float(c.plant.data.xmat[c.carrier_id].reshape(3,3)[2,0])
        if 'yaw_rad' in info:assert g['yaw_rad']==info['yaw_rad']
        if g['latched']:assert g['latch_control_index']-g['stop_entry_control_index']>=50
        assert info['declared_goal_heading_allowed']==bool(g['latched'] and g['eligible'])
        assert g['ramp']==(0. if not g['latched'] else b.quintic((g['control_index']-g['latch_control_index'])*.005/.5))
        assert np.sum(abs(d['goal_heading_command']))<=.15+1e-12
        assert np.sum(abs(d['goal_heading_command']))*g['horizontal_lever']<=.05+1e-12
        result.update(scope='Exact H consumers plus declared goal-only heading torque, native heading reference unchanged. Original free-heading integrity is false on helper rows; separate declared policy validity required.');return result
