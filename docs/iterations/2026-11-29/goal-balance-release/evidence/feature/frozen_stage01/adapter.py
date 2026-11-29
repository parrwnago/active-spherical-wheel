"""I103 J composes frozen H and changes only its goal/rest normal filter mode."""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json,copy
import numpy as np

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
h=module(ROOT/'results/gap_coordinated_recovery_20261129/feature/adapter.py','i103_exact_H_adapter')
gf=module(HERE/'goal_filter.py','i103_goal_filter')


class FeatureAdapter(h.FeatureAdapter):
    def __init__(self,controller):
        super().__init__(controller)
        self.goal_settings=json.loads((HERE/'settings.json').read_text())
        self.filter=gf.GoalAwareControlNormal(self.goal_settings)

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;reference=c.reference_attitude;seen=False
        def observe_plan(normal,acceleration):
            nonlocal seen
            if not seen:
                self.filter.set_plan(velocity,acceleration);seen=True
            return reference(normal,acceleration)
        # H's own pure capture calls this observer before its G/filter update.
        # Later control/diagnostic accessor calls neither replace plan nor advance.
        with patch.object(c,'reference_attitude',observe_plan):
            with super().command_context(velocity):yield
        if not seen:raise AssertionError('One original target construction required')

    def finish(self,info):
        d=super().finish(info);d['goal_release']=copy.deepcopy(d['normal_conditioner']['goal_release'])
        info['gap_recovery']=d
        return d

    def validate(self,info,xy,acceleration,d):
        result=super().validate(info,xy,acceleration,d)
        goal=d['goal_release'];f=d['normal_conditioner'];cfg=self.goal_settings
        np.testing.assert_array_equal(goal['planned_acceleration'],acceleration)
        if 'reference_velocity_m_s' in info:np.testing.assert_array_equal(goal['planned_velocity'],info['reference_velocity_m_s'])
        assert goal['nominal_time_constant_s']==.2
        if goal['mode']=='moving':expected_tau=.2
        elif goal['mode']=='release':
            assert goal['release_start_control_index']-goal['stop_entry_control_index']>=round(.25/.005)
            fraction=(f['control_index']-goal['release_start_control_index'])*.005/.5
            expected_tau=.2*(1.-gf.quintic(fraction))
        else:
            assert goal['mode']=='native_goal' and goal['internal_reset_count']==1
            assert goal['release_completed_control_index']-goal['release_start_control_index']==round(.5/.005)
            assert not f['active'];np.testing.assert_array_equal(d['control_normal'],d['raw_normal'])
            expected_tau=0.
        assert goal['effective_time_constant_s']==expected_tau
        expected_blend=.005/(expected_tau+.005) if f['active'] and not f['initialized_now'] else 0.
        assert f['blend']==expected_blend
        result.update(scope='Exact H before stop-intent dwell; only goal/rest tau release then exact raw normal. Native G/observer/vertical/gain/preview consumers unchanged.')
        return result
