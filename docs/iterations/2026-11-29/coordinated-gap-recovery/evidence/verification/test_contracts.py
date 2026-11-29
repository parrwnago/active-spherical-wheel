from pathlib import Path
import importlib.util
import numpy as np

spec=importlib.util.spec_from_file_location('i99_independent_test',Path(__file__).with_name('verify.py'))
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)


def test_prefix_terminal_mask_is_copy_only():
    p=dict(time_s=np.arange(26601)*.005,command_held_after_row=np.arange(26601)<26600)
    original=p['command_held_after_row'].copy();short=v.prefix(p)
    assert len(short['time_s'])==9001 and not short['command_held_after_row'][-1]
    np.testing.assert_array_equal(p['command_held_after_row'],original)
    assert p['command_held_after_row'][9000]


def test_tilt_chart_change_and_support_use_same_conditioned_direction():
    constants=dict(gravity=9.81,lean_gain=1.,lean_factor=1.,max_lean_deg=28.,weight_N=20.,radius_m=.1,support_feedforward=1.)
    a=np.array([0.,0.,1.]);b=np.array([.1,0.,np.sqrt(.99)])
    qa=v.tilt(a,np.zeros(2),constants);qb=v.tilt(b,np.zeros(2),constants)
    assert qa[2]==0 and qb[2]<0
    assert v.support(a,[10.,10.,0.,0.],np.eye(3),0.,constants)[0]==0
    assert v.support(b,[10.,10.,0.,0.],np.eye(3),0.,constants)[0]<0
