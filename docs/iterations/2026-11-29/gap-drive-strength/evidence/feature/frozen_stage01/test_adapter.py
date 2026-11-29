"""Native input/component ledger integration with a deterministic feedback stub."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import numpy as np

spec=importlib.util.spec_from_file_location('i97_adapter_test',Path(__file__).with_name('adapter.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


class Controller:
    def __init__(self):
        self.weight=18.;self.radius=.12;self.gap_half=.01
        self.params=SimpleNamespace(gap_margin_m=.002)
        self.plant=SimpleNamespace(bounds=np.array([1.5,.6,.6,.6,.6]),fork_id=0,
            data=SimpleNamespace(time=0.,qvel=np.zeros(9),xmat=np.tile(np.eye(3).reshape(1,9),(2,1))))
        self.carrier_id=1;self.calls=0
        self.K=np.zeros((5,18));self.K[0,15]=.5;self.K[1,16]=.2;self.K[2,17]=.3
    def _terrain_feedback(self,qref,vref,ff,normal,measurement,touching):
        self.calls+=1;e=np.zeros(18);e[15:18]=self.plant.data.qvel[6:9]-vref[6:9]
        return ff-self.K@e,dict(K=self.K.copy(),error=e,support_torque=np.zeros(5),reference_qvel=vref.copy())
    def reference_attitude(self,normal,acceleration):return np.array([1.,0.,0.,0.])


def test_single_call_unchanged_native_inputs_and_exact_explicit_extra_ledger():
    c=Controller();a=m.FeatureAdapter(c);q=np.r_[0.,0.,0.,1.,0.,0.,0.,0.,0.,0.]
    v=np.r_[np.zeros(6),.2,-.1,.1];ff=np.zeros(5);normal=np.array([0.,0.,1.]);saved=[x.copy() for x in [q,v,ff,normal]]
    for i in range(151):
        c.plant.data.time=i*.005
        with a.command_context([.02,0.]):
            u,r=c._terrain_feedback(q,v,ff,normal,dict(loads_N=dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.)),True)
        transition=np.array([0.,0.,0.,.001,0.])
        info=dict(requested=u+transition,reference_qpos=q,reference_qvel=v,feedback_reference_qvel=r['reference_qvel'],
            feedback_gain=r['K'],error=r['error'],rolling_feedforward=ff,reference_quat=q[3:7],estimate=dict(normal=normal),
            equilibrium_command=np.zeros(5),support_command=np.zeros(5),lqr_command=-r['K']@r['error'],
            transition_command_delta=transition,heading_command=np.zeros(5),fade_command_delta=np.zeros(5),
            sync_weights=np.zeros(5),drive_fade=1.)
        d=a.finish(info);a.validate(info,np.zeros(2),np.zeros(2),d)
    assert c.calls==151 and np.any(d['extra_presync_command'])
    np.testing.assert_array_equal(info['lqr_command'],-c.K@r['error'])
    np.testing.assert_array_equal(info['extra_escape_command'],d['extra_presync_command'])
    for x,original in zip([q,v,ff,normal],saved):np.testing.assert_array_equal(x,original)
