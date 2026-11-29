"""Exact original G composition, native prefix and two-consumer scope contracts."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import numpy as np

spec=importlib.util.spec_from_file_location('i99_adapter_test',Path(__file__).with_name('adapter.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


class Controller:
    def __init__(self):
        self.weight=18.;self.radius=.12;self.gap_half=.01;self.carrier_id=1
        self.params=SimpleNamespace(gap_margin_m=.002,support_feedforward=1.)
        self.plant=SimpleNamespace(bounds=np.array([1.5,.6,.6,.6,.6]),fork_id=0,
            data=SimpleNamespace(time=0.,qvel=np.zeros(9),xmat=np.tile(np.eye(3).reshape(1,9),(2,1))))
        self.estimator=SimpleNamespace(normal=np.array([0.,0.,1.]));self._held=None
        self.K=np.zeros((5,18));self.K[0,4]=.5;self.K[1,3]=.2;self.K[2,3]=.3
        self.feedback_calls=0
    def reference_attitude(self,normal,acceleration):
        theta=-np.arctan2(normal[0],normal[2])+float(acceleration[0])*.001
        return np.array([np.cos(theta/2),0.,np.sin(theta/2),0.])
    def support_torque(self,normal,loads):
        result=np.zeros(5);lever=self.weight*self.radius;total=sum(loads.values())
        result[0]=-lever*normal[0]
        if total>1e-6:
            result[1]=lever*normal[1]*loads['shell_A']/total
            result[2]=lever*normal[1]*loads['shell_B']/total
        return result
    def _terrain_feedback(self,q,v,ff,normal,measurement,touching):
        self.feedback_calls+=1
        if touching:self._held=dict(loads=dict(measurement['loads_N']))
        loads=self._held['loads'] if self._held is not None else measurement['loads_N']
        support=self.params.support_feedforward*self.support_torque(normal,loads)
        e=np.zeros(18);e[3:6]=2*q[4:7]
        used=v.copy();used[2]=-float(normal[:2]@v[:2])/max(normal[2],.2)
        return ff+support-self.K@e,dict(K=self.K.copy(),error=e,support_torque=support,reference_qvel=used)


def step(c,a,i,theta=None,touching=True,scope_check=False):
    theta=.02+.01*np.sin(i*.05) if theta is None else theta
    normal=np.array([np.sin(theta),0.,np.cos(theta)]);c.estimator.normal=normal.copy()
    c.plant.data.time=i*.005;acc=np.array([.001,0.]);xy=np.array([0.,0.]);v=np.r_[.02,0.,np.zeros(7)];ff=np.zeros(5)
    loads=dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.) if touching else dict(shell_A=0.,shell_B=0.,belt_A=0.,belt_B=0.)
    with a.command_context([.02,0.]):
        q=np.r_[0.,0.,1.,1.,0.,0.,0.,0.,0.,0.];q[3:7]=c.reference_attitude(normal,acc);raw=q[3:7].copy()
        command,r=c._terrain_feedback(q,v,ff,normal,dict(loads_N=loads),touching)
        if scope_check:
            # These accesses occur after feedback, while the outer context is
            # still open, and must use the original RAW input without updates.
            np.testing.assert_array_equal(c.reference_attitude(normal,acc),raw)
            np.testing.assert_array_equal(c.support_torque(normal,c._held['loads']),m.support_formula(c,normal,c._held['loads']))
        info=dict(requested=command,reference_qpos=q,reference_qvel=v,reference_quat=raw,
            feedback_reference_qvel=r['reference_qvel'],feedback_gain=r['K'],error=r['error'],
            rolling_feedforward=ff,equilibrium_command=np.zeros(5),support_command=r['support_torque'],
            lqr_command=-r['K']@r['error'],transition_command_delta=np.zeros(5),heading_command=np.zeros(5),
            fade_command_delta=np.zeros(5),sync_weights=np.zeros(5),drive_fade=1.,estimate=dict(normal=normal))
    d=a.finish(info)
    if hasattr(a,'validate'):a.validate(info,xy,acc,d)
    else:m.g.validate(c,info,xy,acc,d)
    return info,d


def test_original_G_prefix_and_state_machine_are_reused_exactly():
    cg,ch=Controller(),Controller();G=m.g.FeatureAdapter(cg);H=m.FeatureAdapter(ch)
    differences=[]
    for i in range(121):
        a,g=step(cg,G,i);b,h=step(ch,H,i,scope_check=i>50)
        for key in ['mode','reason','eligible','entry_dwell_s','selected_rim'] :assert g[key]==h[key]
        for key in ['offset_rad','offset_rate_rad_s','latched_direction_xy','target_offset_rad']:np.testing.assert_array_equal(g[key],h[key])
        if not h['normal_conditioner']['active'] or h['normal_conditioner']['initialized_now']:
            for key in ['requested','reference_qpos','reference_qvel','feedback_gain','error','support_command']:np.testing.assert_array_equal(a[key],b[key])
        else:differences.append(not np.array_equal(a['reference_quat'],b['reference_quat']))
        np.testing.assert_array_equal(a['feedback_gain'],b['feedback_gain'])
        np.testing.assert_array_equal(a['reference_qvel'],b['reference_qvel'])
        np.testing.assert_array_equal(a['feedback_reference_qvel'],b['feedback_reference_qvel'])
        np.testing.assert_array_equal(cg.estimator.normal,ch.estimator.normal)
    assert any(differences) and cg.feedback_calls==ch.feedback_calls==121
    assert h['original_feedback_calls']==h['original_support_consumer_calls']==h['original_reference_construction_calls']==1


def test_held_support_weights_and_raw_vertical_rule_remain_native():
    c=Controller();H=m.FeatureAdapter(c)
    for i in range(101):step(c,H,i)
    info,d=step(c,H,101,theta=.04,touching=False,scope_check=True)
    assert d['support_loads_N']==dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.)
    assert not np.any(d['supplied_inferred_loads_N'])
    raw=d['raw_normal'];expected=-float(raw[:2]@info['reference_qvel'][:2])/max(raw[2],.2)
    assert info['feedback_reference_qvel'][2]==expected
    assert d['normal_conditioner']['active']


def test_reset_clears_G_and_conditioner_and_raw_accessors_do_not_advance_it():
    c=Controller();H=m.FeatureAdapter(c)
    for i in range(101):step(c,H,i)
    before=H.filter.snapshot();raw=c.estimator.normal.copy()
    c.reference_attitude(raw,np.zeros(2));c.support_torque(raw,c._held['loads'])
    np.testing.assert_array_equal(H.filter.snapshot()['control_normal'],before['control_normal'])
    H.reset();assert H.filter.snapshot() is None and H.G.previous_requested is None
    info,d=step(c,H,0);assert not d['normal_conditioner']['active'] and d['mode']=='idle'
