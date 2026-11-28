"""Pure I87 policy/frame/causality contracts; no controller or physics runs."""
from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rate_policy import DesiredUpRate, minimal_up_rate, rotation, window_weight


def qy(angle): return np.array([np.cos(angle/2), 0., np.sin(angle/2), 0.])


def test_backward_geodesic_rate_exact_axis_and_perpendicular_up():
    previous, current = rotation(qy(.2))[:, 2], rotation(qy(.203))[:, 2]
    omega = minimal_up_rate(previous, current, .005)
    np.testing.assert_allclose(omega, [0., .6, 0.], atol=2e-14, rtol=0)
    assert abs(omega@current) < 1e-14


def test_zero_and_antipodal_up_have_distinct_semantics():
    np.testing.assert_array_equal(minimal_up_rate([0., 0., 1.], [0., 0., 1.], .005), np.zeros(3))
    with pytest.raises(ValueError, match='Antipodal'):
        minimal_up_rate([0., 0., 1.], [0., 0., -1.], .005)
    with pytest.raises(ValueError, match='Unit'):
        minimal_up_rate([0., 0., 2.], [0., 0., 1.], .005)


def test_window_endpoints_and_accumulated_clock_are_exact_zero():
    for t in [0., 105.4-2e-11, 105.4, 105.4+2e-11, 106.3-2e-11, 106.3, 133.]:
        assert window_weight(t) == 0.
    assert window_weight(105.45) == pytest.approx(.5, abs=1e-12)
    assert window_weight(106.25) == pytest.approx(.5, abs=1e-12)
    assert window_weight(105.8) == 1.


def test_history_tracks_before_activation_and_caps_rate_before_envelope():
    p = DesiredUpRate(True)
    p.update(105.395, qy(0.), np.eye(3))
    boundary = p.update(105.4, qy(.04), np.eye(3))
    assert boundary['raw_rate_clipped']
    np.testing.assert_array_equal(boundary['rate_world_rad_s'], np.zeros(3))
    active = p.update(105.405, qy(.08), np.eye(3))
    assert np.linalg.norm(active['bounded_rate_world_rad_s']) == pytest.approx(np.pi/3)
    np.testing.assert_allclose(active['rate_world_rad_s'], active['bounded_rate_world_rad_s']*active['window_weight'], atol=1e-15)
    np.testing.assert_allclose(active['previous_up_world'], rotation(qy(.04))[:, 2], atol=0, rtol=0)


def test_actual_body_frame_conversion_and_no_added_up_spin():
    p = DesiredUpRate(True)
    yaw = .9
    body = np.array([[np.cos(yaw), -np.sin(yaw), 0.], [np.sin(yaw), np.cos(yaw), 0.], [0., 0., 1.]])
    p.update(105.6, qy(.2), body)
    row = p.update(105.605, qy(.203), body)
    np.testing.assert_allclose(row['rate_body_rad_s'], body.T@np.array([0., .6, 0.]), atol=1e-12, rtol=0)
    np.testing.assert_allclose(body@row['rate_body_rad_s'], row['rate_world_rad_s'], atol=1e-14)
    assert abs(row['rate_world_rad_s']@row['desired_up_world']) < 1e-14


def test_same_clock_cache_is_independent_and_rejects_inconsistent_inputs():
    p = DesiredUpRate(True)
    p.update(105.6, qy(0.), np.eye(3))
    row = p.update(105.605, qy(.002), np.eye(3))
    row['rate_world_rad_s'][:] = 99.
    cached = p.update(105.605, qy(.002), np.eye(3))
    np.testing.assert_allclose(cached['rate_world_rad_s'], [0., .4, 0.], atol=1e-12, rtol=0)
    with pytest.raises(ValueError, match='same clock'):
        p.update(105.605, qy(.003), np.eye(3))


def test_disabled_arm_is_exact_zero_but_keeps_matching_history():
    enabled, disabled = DesiredUpRate(True), DesiredUpRate(False)
    for i, t in enumerate([105.6, 105.605, 105.61]):
        a = enabled.update(t, qy(.001*i), np.eye(3))
        b = disabled.update(t, qy(.001*i), np.eye(3))
        np.testing.assert_array_equal(a['raw_rate_world_rad_s'], b['raw_rate_world_rad_s'])
        np.testing.assert_array_equal(b['rate_body_rad_s'], np.zeros(3))
        assert not b['override_angular_reference']


def test_clock_gap_backward_reset_and_bad_rotation_are_explicit():
    p = DesiredUpRate(True)
    p.update(105., qy(0.), np.eye(3))
    with pytest.raises(ValueError, match='backward'): p.update(104., qy(0.), np.eye(3))
    with pytest.raises(ValueError, match='5ms'): p.update(105.01, qy(0.), np.eye(3))
    p.reset(); p.update(0., qy(0.), np.eye(3))
    with pytest.raises(ValueError, match='proper rotation'):
        p.update(.005, qy(0.), np.diag([-1., 1., 1.]))
