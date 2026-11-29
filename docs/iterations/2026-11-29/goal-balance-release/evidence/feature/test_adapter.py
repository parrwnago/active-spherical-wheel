"""J must remain exactly H before its new goal-release consumer effect."""
from pathlib import Path
import importlib.util
import numpy as np

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
m=module(HERE/'adapter.py','i103_adapter_test')
oldtest=module(ROOT/'results/gap_coordinated_recovery_20261129/feature/test_adapter.py','i103_exact_H_test_fixture')


def step(c,a,i):
    angle=.02+.01*np.sin(i*.05);normal=np.array([np.sin(angle),0.,np.cos(angle)])
    c.estimator.normal=normal.copy();c.plant.data.time=i*.005
    desired=np.array([.02,0.]) if i<100 else np.zeros(2);acc=np.array([.001,0.]) if i<100 else np.zeros(2)
    v=np.r_[desired,np.zeros(7)];ff=np.zeros(5);loads=dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.)
    with a.command_context(desired):
        q=np.r_[0.,0.,1.,1.,0.,0.,0.,0.,0.,0.];q[3:7]=c.reference_attitude(normal,acc);raw=q[3:7].copy()
        command,r=c._terrain_feedback(q,v,ff,normal,dict(loads_N=loads),True)
        info=dict(requested=command,reference_qpos=q,reference_qvel=v,reference_quat=raw,reference_velocity_m_s=desired,
            feedback_reference_qvel=r['reference_qvel'],feedback_gain=r['K'],error=r['error'],rolling_feedforward=ff,
            equilibrium_command=np.zeros(5),support_command=r['support_torque'],lqr_command=-r['K']@r['error'],
            transition_command_delta=np.zeros(5),heading_command=np.zeros(5),fade_command_delta=np.zeros(5),
            sync_weights=np.zeros(5),drive_fade=1.,estimate=dict(normal=normal))
    d=a.finish(info);a.validate(info,np.zeros(2),acc,d);return info,d


def test_exact_H_prefix_and_changed_goal_consumers_only():
    ch,cj=oldtest.Controller(),oldtest.Controller();H=m.h.FeatureAdapter(ch);J=m.FeatureAdapter(cj);first=None
    for i in range(301):
        old,hd=step(ch,H,i);new,jd=step(cj,J,i)
        if not np.array_equal(old['requested'],new['requested']) and first is None:first=i
        if i<=150:
            for key in ['requested','reference_qpos','reference_qvel','feedback_gain','error','support_command']:np.testing.assert_array_equal(old[key],new[key])
        for key in ['reference_qvel','feedback_reference_qvel','feedback_gain','rolling_feedforward']:np.testing.assert_array_equal(old[key],new[key])
        np.testing.assert_array_equal(hd['offset_rad'],jd['offset_rad'])
        np.testing.assert_array_equal(ch.estimator.normal,cj.estimator.normal)
    assert first==151 and jd['goal_release']['mode']=='native_goal'
    np.testing.assert_array_equal(jd['control_base_reference_quat'],jd['raw_native_reference_quat'])
    assert cj.feedback_calls==301


def test_adapter_reset_rearms_both_G_and_goal_filter():
    c=oldtest.Controller();J=m.FeatureAdapter(c)
    for i in range(270):step(c,J,i)
    assert J.filter.snapshot()['goal_release']['mode']=='native_goal'
    J.reset();info,d=step(c,J,0)
    assert d['goal_release']['mode']=='moving' and not d['normal_conditioner']['active']
