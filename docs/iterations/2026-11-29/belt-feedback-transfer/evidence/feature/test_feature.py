"""Focused output-isolation, timing and actual-preview-ledger contracts."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util,json
import numpy as np
import pytest
HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i100_feature_test',HERE/'adapter.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
CFG=json.loads((HERE/'settings.json').read_text())

@pytest.mark.parametrize('time,active',[(20.585,False),(20.590-2e-11,True),(20.995,True),(21.-2e-11,False),(21.005,False)])
def test_exact_half_open_control_index_window(time,active):
    native=np.array([-0.,1.,2.,3.,4.]);lqr=np.array([1.,2.,3.,4.,.7]);d=m.mask.cancel_belt_feedback(native,lqr,time,CFG)
    assert d['active_window']==active
    assert d['feedback_mask_delta'][4]==(-.7 if active else 0.)
    assert d['used_presync_command'][:4].tobytes()==native[:4].tobytes()
    if not active:assert d['used_presync_command'].tobytes()==native.tobytes()

@pytest.mark.parametrize('feedback',[.5,-.5,0.])
def test_removes_only_feedback_sign_and_keeps_feedforward(feedback):
    baseline=np.array([.2,-.1,.3,.04,.02]);lqr=np.array([.1,.2,-.3,.05,feedback]);native=baseline+lqr
    d=m.mask.cancel_belt_feedback(native,lqr,20.7,CFG)
    np.testing.assert_array_equal(d['used_presync_command'][:4],native[:4])
    np.testing.assert_allclose(d['used_presync_command'][4],.02,atol=1e-15,rtol=0)
    np.testing.assert_array_equal(d['native_lqr_command'],lqr)

def test_rejects_off_grid_without_hidden_clock_taper():
    with pytest.raises(ValueError,match='fixed control grid'):m.mask.cancel_belt_feedback(np.zeros(5),np.zeros(5),20.591,CFG)

class Controller:
    def __init__(self):
        self.plant=SimpleNamespace(data=SimpleNamespace(time=20.7),bounds=np.array([1.5,.6,.6,.6,.6]))
        self.calls=0;self.K=np.zeros((5,18));self.K[4,3]=2.;self.K[2,4]=.5
        self.eq=np.array([.01,.02,.03,.04,.05]);self.support=np.array([.02,.01,0.,0.,0.]);self._sync=None
    def _terrain_feedback(self,q,v,ff,n,measurement,touching):
        self.calls+=1;e=np.zeros(18);e[3]=-.2;e[4]=.1
        return self.eq+ff+self.support-self.K@e,dict(K=self.K.copy(),error=e,reference_qvel=v.copy(),support_torque=self.support.copy())
    def reference_attitude(self,n,a):return np.array([1.,0.,0.,0.])

@pytest.mark.parametrize('preview_weight',[0.,.4,1.])
def test_native_inputs_single_call_and_live_preview_preserved(preview_weight):
    c=Controller();adapter=m.FeatureAdapter(c);q=np.r_[0.,0.,0.,1.,0.,0.,0.,0.,0.,0.];v=np.zeros(9);ff=np.array([0.,0.,0.,.01,.02]);normal=np.array([0.,0.,1.]);saved=[x.copy() for x in [q,v,ff,normal]]
    with adapter.command_context(np.zeros(2)):
        command,returned=c._terrain_feedback(q,v,ff,normal,dict(loads_N=dict(shell_A=0.,shell_B=0.,belt_A=0.,belt_B=18.)),True)
    weights=np.array([0.,0.,0.,0.,preview_weight]);preview=np.array([0.,0.,0.,0.,-.3]);c._sync=dict(commands=preview)
    post=(1.-weights)*command+weights*preview;transition=post-command
    heading=np.array([0.,.001,0.,0.,0.]);fade=np.array([-.002,0.,0.,0.,0.]);requested=post+heading+fade
    info=dict(reference_qpos=q,reference_qvel=v,feedback_reference_qvel=returned['reference_qvel'],feedback_gain=returned['K'],error=returned['error'],rolling_feedforward=ff,support_command=c.support,reference_quat=q[3:7],estimate=dict(normal=normal),equilibrium_command=c.eq,lqr_command=-returned['K']@returned['error'],sync_weights=weights,transition_command_delta=transition,heading_command=heading,fade_command_delta=fade,drive_fade=.9,requested=requested,clipping_command_delta=np.clip(requested,-c.plant.bounds,c.plant.bounds)-requested)
    d=adapter.finish(info);adapter.validate(info,np.zeros(2),np.zeros(2),d)
    assert c.calls==1
    for value,original in zip([q,v,ff,normal],saved):np.testing.assert_array_equal(value,original)
    np.testing.assert_array_equal(info['lqr_command'],-c.K@returned['error'])
    assert d['post_sync_command'][4]==post[4]
    np.testing.assert_allclose(d['effective_feedback_mask_delta_after_sync'][4],(1-preview_weight)*(-.4),atol=1e-15,rtol=0)
    if preview_weight==1.:assert d['post_sync_command'][4]==preview[4]
