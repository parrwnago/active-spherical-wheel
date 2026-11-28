"""I88 projection, causality and sampled final-reference guarantees; no physics."""
from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rate_policy import DesiredUpRate, minimal_up_rate, project_rate_lens, rotation, window_weight


def quat(vector):
    vector = np.asarray(vector, float); angle = np.linalg.norm(vector)
    return np.r_[np.cos(angle/2), vector*(.5 if angle == 0 else np.sin(angle/2)/angle)]


def test_native_raw_geodesic_and_weight_remain_i87_semantics():
    u0, u1 = rotation(quat([0, .2, 0]))[:, 2], rotation(quat([0, .203, 0]))[:, 2]
    np.testing.assert_allclose(minimal_up_rate(u0, u1, .005), [0, .6, 0], atol=2e-14, rtol=0)
    assert window_weight(105.45) == pytest.approx(.5, abs=1e-12)
    for t in [0.,105.4-2e-11,105.4,105.4+2e-11,106.3-2e-11,106.3,133.]:
        assert window_weight(t) == 0.
    with pytest.raises(ValueError, match='Antipodal'):
        minimal_up_rate([0,0,1],[0,0,-1],.005)


def test_lens_feasible_target_and_single_constraint_solutions():
    previous = np.array([.2,0,0])
    value, branch = project_rate_lens([.25,0,0],previous,.1,.8)
    np.testing.assert_array_equal(value,[.25,0,0]); assert branch == 'target_feasible'
    value, branch = project_rate_lens([.8,0,0],previous,.1,.8)
    np.testing.assert_allclose(value,[.3,0,0],atol=1e-15); assert branch == 'slew_ball'
    value, branch = project_rate_lens([0,2,0],np.zeros(3),2.,.4)
    np.testing.assert_allclose(value,[0,.4,0],atol=1e-15); assert branch == 'origin_ball'


def test_two_active_constraints_satisfy_projection_variational_inequality():
    target, previous, r, R = np.array([.6,.8,.3]),np.array([.8,0,0]),.5,.6
    p, branch = project_rate_lens(target,previous,r,R)
    assert branch == 'intersection_circle'
    assert np.linalg.norm(p) == pytest.approx(R,abs=1e-14)
    assert np.linalg.norm(p-previous) == pytest.approx(r,abs=1e-14)
    rng=np.random.default_rng(674)
    samples=rng.uniform(-R,R,(50000,3))
    feasible=samples[(np.linalg.norm(samples,axis=1)<=R)&(np.linalg.norm(samples-previous,axis=1)<=r)]
    assert len(feasible)>100
    assert np.max((feasible-p)@(target-p))<=1e-12


def test_projection_rotational_covariance_and_tangent_endpoint():
    matrix=rotation(quat([.2,-.5,.3]));target=np.array([.6,.8,.3]);previous=np.array([.8,0,0])
    p,_=project_rate_lens(target,previous,.5,.6)
    rotated,_=project_rate_lens(matrix@target,matrix@previous,.5,.6)
    np.testing.assert_allclose(rotated,matrix@p,atol=2e-15,rtol=0)
    p,_=project_rate_lens([0,2,0],[.8,0,0],.2,.6)
    np.testing.assert_allclose(p,[.6,0,0],atol=1e-14,rtol=0)


def test_empty_and_zero_radius_lenses_are_explicit():
    with pytest.raises(ValueError,match='empty'):
        project_rate_lens([0,0,0],[1,0,0],.1,.1)
    np.testing.assert_array_equal(project_rate_lens([1,1,0],[.01,0,0],.02,0)[0],np.zeros(3))
    np.testing.assert_array_equal(project_rate_lens([1,1,0],[.2,0,0],0,.3)[0],[.2,0,0])


def test_adversarial_targets_obey_final_slew_magnitude_and_exact_release():
    policy=DesiredUpRate(True);rows=[]
    for tick in range(21078,21263):
        t=tick*.005-2e-11
        native=quat([.30*np.sin(tick*.73),.30*np.cos(tick*.37),0])
        rows.append(policy.update(t,native,np.eye(3)))
    rates=np.array([r['rate_world_rad_s'] for r in rows])
    assert np.max(np.linalg.norm(rates,axis=1))<=np.pi/3+1e-12
    assert np.max(np.linalg.norm(np.diff(rates,axis=0),axis=1)/.005)<=np.radians(150)+1e-10
    for row in rows:
        if row['logical_tick']<=21080 or row['logical_tick']>=21260:
            np.testing.assert_array_equal(row['rate_world_rad_s'],np.zeros(3))
        assert np.linalg.norm(row['rate_world_rad_s'])<=row['origin_radius_rad_s']+1e-12
    assert any(row['projection_limited'] for row in rows)
    assert rows[-4]['logical_tick']==21259
    assert np.linalg.norm(rows[-4]['rate_world_rad_s'])<=np.radians(150)*.005+1e-12


def test_nominal_endpoint_not_abruptly_zeroed_after_accumulated_clock_drift():
    policy=DesiredUpRate(True)
    last=None
    for tick in range(21080,21261):
        row=policy.update(tick*.005-2.4e-11,quat([0,.002*(tick-21080),0]),np.eye(3))
        if last is not None:
            assert np.linalg.norm(row['rate_world_rad_s']-last['rate_world_rad_s'])/.005<=np.radians(150)+1e-10
        last=row
    np.testing.assert_array_equal(last['rate_world_rad_s'],np.zeros(3))


def test_world_state_body_frame_and_current_up_spin_are_recorded_honestly():
    policy=DesiredUpRate(True);body=rotation(quat([0,0,.9]))
    policy.update(105.6,quat([0,0,0]),body)
    row=policy.update(105.605,quat([.01,.02,0]),body)
    np.testing.assert_allclose(body@row['rate_body_rad_s'],row['rate_world_rad_s'],atol=1e-15,rtol=0)
    assert row['rate_slew_rad_s2']==pytest.approx(np.linalg.norm(row['slew_delta_world_rad_s'])/.005)
    assert row['state_up_spin_rad_s']==pytest.approx(row['rate_world_rad_s']@row['desired_up_world'])


def test_same_clock_cache_does_not_advance_or_alias_world_state():
    policy=DesiredUpRate(True)
    policy.update(105.6,quat([0,0,0]),np.eye(3))
    row=policy.update(105.605,quat([0,.01,0]),np.eye(3)); saved=row['rate_world_rad_s'].copy()
    row['rate_world_rad_s'][:]=99
    cached=policy.update(105.605,quat([0,.01,0]),np.eye(3))
    np.testing.assert_array_equal(cached['rate_world_rad_s'],saved)
    with pytest.raises(ValueError,match='same clock'):
        policy.update(105.605,quat([0,.02,0]),np.eye(3))


def test_disabled_arm_has_zero_final_state_but_tracks_raw_targets():
    active, native=DesiredUpRate(True),DesiredUpRate(False)
    for i in range(5):
        t=105.6+i*.005;q=quat([0,.01*i,0])
        a,b=active.update(t,q,np.eye(3)),native.update(t,q,np.eye(3))
        np.testing.assert_array_equal(a['raw_rate_world_rad_s'],b['raw_rate_world_rad_s'])
        np.testing.assert_array_equal(a['desired_rate_world_rad_s'],b['desired_rate_world_rad_s'])
        np.testing.assert_array_equal(b['rate_world_rad_s'],np.zeros(3))
        np.testing.assert_array_equal(b['previous_rate_world_rad_s'],np.zeros(3))
        assert not b['override_angular_reference']


def test_clock_gaps_bad_frames_and_offgrid_boundaries_fail_before_update():
    policy=DesiredUpRate(True);policy.update(105.,quat([0,0,0]),np.eye(3))
    with pytest.raises(ValueError,match='backward'):policy.update(104.,quat([0,0,0]),np.eye(3))
    with pytest.raises(ValueError,match='5ms'):policy.update(105.01,quat([0,0,0]),np.eye(3))
    with pytest.raises(ValueError,match='grid'):policy.update(105.001,quat([0,0,0]),np.eye(3))
    with pytest.raises(ValueError,match='proper rotation'):policy.update(105.005,quat([0,0,0]),np.diag([-1.,1.,1.]))
    policy.reset();policy.update(0.,quat([0,0,0]),np.eye(3))
