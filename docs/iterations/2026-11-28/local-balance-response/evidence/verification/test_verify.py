"""Synthetic independent I90 arithmetic and native-coordinate contracts."""
import json
from pathlib import Path
import numpy as np
import pytest
from verify import rotations,world_rates,norm_stats,group_scores,feedback_error,compute
D=json.loads(Path(__file__).with_name('definitions.json').read_text())


def test_world_angular_rate_uses_each_own_body_orientation():
    q=np.zeros((2,10));q[0,3]=1.;q[1,3:7]=[2**-.5,0,0,2**-.5]
    v=np.zeros((2,9));v[:,3]=1.
    np.testing.assert_allclose(world_rates(q,v),[[1,0,0],[0,1,0]],atol=1e-15)


def test_vector_rms_is_norm_not_component_average():
    r=norm_stats([[3,4,0],[0,0,0]])
    assert r['maximum']==5.
    assert r['rms']==pytest.approx(np.sqrt(12.5))


def test_informative_perfect_increment_passes_all_group_gates():
    a=np.tile([.01,0,0],(46,1));r=group_scores(a,a,D['translation'],.2)
    assert r['passed'] and all(r['checks'].values())
    assert r['fractional_rms_improvement']==1.


def test_unresolved_group_stops_even_with_perfect_prediction():
    a=np.tile([.0001,0,0],(46,1));r=group_scores(a,a,D['translation'],.2)
    assert not r['passed'] and not r['checks']['informative']


def test_worst_tail_gate_is_not_hidden_by_good_rms():
    a=np.tile([.01,0,0],(46,1));p=a.copy();p[-1,0]+=.004
    r=group_scores(a,p,D['translation'],.2)
    assert r['checks']['rms_error'] and not r['checks']['max_error'] and not r['passed']


def test_native_feedback_heading_tangent_velocity_and_zeroed_cyclic_errors():
    q=np.array([1.,2.,3.,2**-.5,0,0,2**-.5,20.,30.,40.]);v=np.zeros(9)
    v[:3]=[2.,4.,0.];ref=np.zeros(9);ref[:2]=[1.,1.]
    e,vr=feedback_error(q,v,[.5,1.],[1.,0,0,0],[0.,0.,0.],ref,np.array([.1,.2,1.]),.12)
    np.testing.assert_allclose(e[:2],[1.,-.5],atol=1e-15)
    np.testing.assert_allclose(e[3:6],0.,atol=1e-15)
    assert e[2]==0. and e[7]==0. and e[8]==0.
    assert e[6]==pytest.approx(1/.12)
    np.testing.assert_allclose(e[9:12],[3.,-1.,.3],atol=1e-15)
    assert vr[2]==pytest.approx(-.3)


def test_full_metric_rejects_attitude_error_independently_of_velocity():
    q=np.zeros((46,10));q[:,3]=1.;v=np.zeros((46,9))
    target_v=v.copy();target_v[:,0]=.01;target_v[:,3]=.02
    qp=q.copy();angle=np.radians(.1);qp[:,3:7]=[np.cos(angle/2),np.sin(angle/2),0,0]
    pv=target_v.copy()
    pred=dict(start_qpos=q,start_qvel=v,predicted_qpos=qp,predicted_qvel=pv)
    m,_=compute(pred,q,target_v,D)
    assert not m['all_primary_gates_pass'] and not m['up_checks']['maximum']


def test_exact_informative_floor_is_not_a_resolved_group():
    rules=dict(informative_floor=.125,rms_relative=.2,max_floor=.5,max_relative=.35)
    a=np.array([[.125,0.,0.]])
    result=group_scores(a,a,rules,.2)
    assert result['actual_increment']['rms']==rules['informative_floor']
    assert not result['checks']['informative'] and not result['passed']
