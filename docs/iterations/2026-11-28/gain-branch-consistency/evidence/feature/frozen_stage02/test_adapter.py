"""Adapter scope/hold contracts with a simple deterministic feedback stub."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import numpy as np

spec=importlib.util.spec_from_file_location('i96_adapter_tested',Path(__file__).with_name('adapter.py'))
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)


class Controller:
    def __init__(self):
        g=np.zeros((4,5,18));g[:,1,3]=[-30.,-28.,29.,27.]
        phases=np.array([1.,1.2,1.9,2.1])
        self.feedback=SimpleNamespace(supports=dict(shell_A=(phases,g)))
        def native(phase,loads):
            return mod.lookup_module.interpolate(phases,g,phase)[0]
        self.feedback._gain=native
        self.ordinary=dict(design=dict(K=np.zeros((5,18))))
        self.ordinary['design']['K'][0]=np.arange(18.)
        self.plant=SimpleNamespace(data=SimpleNamespace(time=101.8,qpos=np.r_[np.zeros(7),1.4,0.,0.]))
        self._held=None;self.calls=0

    def _terrain_feedback(self,qref,vref,feedforward,normal,measurement,touching):
        self.calls+=1
        if touching:
            gain=self.feedback._gain(1.6,measurement['loads_N'])
            self._held=dict(gain=gain.copy())
        elif self._held is not None:gain=self._held['gain'].copy()
        else:gain=self.ordinary['design']['K'].copy()
        gain[0]=self.ordinary['design']['K'][0]
        error=np.zeros(18);error[3]=.1
        return feedforward-gain@error,dict(K=gain,error=error,effective_phase_rad=1.6)

    def reference_attitude(self,normal,acceleration):return np.array([1.,0.,0.,0.])


def call(c,a,touching=True):
    q=np.r_[0.,0.,0.,1.,0.,0.,0.,0.,0.,0.];v=np.zeros(9);f=np.zeros(5);normal=np.array([0.,0.,1.])
    originals=[x.copy() for x in [q,v,f,normal]]
    with a.command_context(np.zeros(2)):
        u,r=c._terrain_feedback(q,v,f,normal,dict(loads_N=dict(shell_A=1.)),touching)
    info=dict(requested=u,feedback_gain=r['K'],error=r['error'],reference_qpos=q,reference_qvel=v,rolling_feedforward=f,reference_quat=q[3:7],estimate=dict(normal=normal),lqr_command=u)
    diag=a.finish(info);a.validate(info,np.zeros(2),np.zeros(2),diag)
    for x,original in zip([q,v,f,normal],originals):np.testing.assert_array_equal(x,original)
    return diag


def test_active_gain_only_scope_and_single_original_call():
    c=Controller();a=mod.FeatureAdapter(c);d=call(c,a)
    assert c.calls==1 and d['gain_changed'] and d['active_window']
    assert d['used_gain'][1,3]==-28
    np.testing.assert_array_equal(d['used_gain'][0],d['raw_native_gain'][0])


def test_native_outside_half_open_window():
    c=Controller();a=mod.FeatureAdapter(c)
    for t in [101.795,104.2,105.]:
        c.plant.data.time=t;d=call(c,a)
        assert not d['gain_changed'] and not d['active_window']


def test_accumulated_float_clock_uses_exact_control_indices():
    c=Controller();a=mod.FeatureAdapter(c)
    c.plant.data.time=101.8-2e-11;start=call(c,a)
    assert start['active_window'] and start['control_index']==20360
    c.plant.data.time=104.2-2e-11;end=call(c,a)
    assert not end['active_window'] and end['control_index']==20840


def test_active_airborne_hold_then_exact_native_hold_restore():
    c=Controller();a=mod.FeatureAdapter(c);d=call(c,a)
    used=d['used_gain'].copy();native=d['raw_native_gain'].copy()
    c.plant.data.time=101.805;held=call(c,a,False)
    np.testing.assert_array_equal(held['used_gain'],used)
    c.plant.data.time=104.2;restored=call(c,a,False)
    assert restored['native_hold_restored_outside_window']
    np.testing.assert_array_equal(restored['used_gain'],native)
    assert not restored['gain_changed']
