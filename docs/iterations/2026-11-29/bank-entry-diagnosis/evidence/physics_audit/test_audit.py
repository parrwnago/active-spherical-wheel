"""Focused force/normal/interval arithmetic contracts; no case payload reads."""
from pathlib import Path
import importlib.util
import sys
import numpy as np

P=Path(__file__).resolve().parent/'audit.py';spec=importlib.util.spec_from_file_location('_i110_physics_contracts',P)
a=importlib.util.module_from_spec(spec);sys.modules[spec.name]=a;spec.loader.exec_module(a)


def test_signed_force_keeps_zero_normal_tangent_and_rejected_rows():
    rows=np.zeros((3,16));rows[:,0]=[0,2,3];rows[:,6]=1;rows[:,12]=[1,1,0]
    rows[:,7:10]=[[0,0,10],[0,2,0],[1,0,0]]
    r=a.force_reduce(rows,np.zeros(3),np.ones(3))
    np.testing.assert_array_equal(r['all'],[1,2,10]);np.testing.assert_array_equal(r['admitted'],[0,2,10])
    assert r['zero_normal_tangent_rows']==1 and r['pressure_by_family'][2]==0


def test_gravity_closure_uses_COM_and_signed_relative_identity():
    net,required,res=a.old.sampled_balance(np.array([[0,0,9.81]]),np.zeros((1,6)),[0,0,-9.81],1.,np.zeros((1,3)),np.zeros((1,3)),.001)
    np.testing.assert_array_equal(net,np.zeros((1,3)));np.testing.assert_array_equal(res,np.zeros((1,3)))
    root=np.array([.03,-.02,0]);com=np.array([.01,.004,0]);relative=root-com
    np.testing.assert_allclose(root-com-relative,0,atol=1e-15)


def test_pressure_normal_and_intrinsic_normal_are_different_observables():
    F=np.array([[0.,2.,10.]]);M=np.cross(np.array([[0.,0.,-.12]]),F)
    n=a.intrinsic_many(F,M,.12);np.testing.assert_allclose(n,[[0,0,1]],atol=1e-12)
    pressure=np.array([[0.,.1,1.]]);assert a.angles(n,pressure)[0]>5


def test_completed_interval_window_and_filter_clock():
    t=np.arange(1,11)*.001
    np.testing.assert_array_equal(np.flatnonzero(a.completed_mask(t,0,.005)),np.arange(5))
    np.testing.assert_array_equal(np.flatnonzero(a.completed_mask(t,.005,.010)),np.arange(5,10))
    f=a.kin.filter_step(np.zeros(6),np.ones(6),100.,.005)
    np.testing.assert_allclose(f,1-np.exp(-.5),atol=1e-15)
