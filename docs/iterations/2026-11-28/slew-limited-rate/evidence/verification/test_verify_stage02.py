"""Independent frame, causality and continuity checks; no campaign data."""
import unittest
import numpy as np
from verify_stage02 import (rotation, independent_rate, ramp_weight, compare,
                    persistent_after_entry, projection_certificate)


class IndependentContracts(unittest.TestCase):
    def test_up_rate_has_expected_axis_and_cap(self):
        a = np.array([0., .002, .02])
        up = np.column_stack((np.sin(a), np.zeros(3), np.cos(a)))
        previous, raw, capped = independent_rate(up, np.array([0., .005, .01]))
        np.testing.assert_allclose(raw[1], [0., .4, 0.], atol=1e-12)
        np.testing.assert_allclose(capped[2], [0., np.pi/3., 0.], atol=1e-12)
        np.testing.assert_array_equal(previous[1:], up[:-1])

    def test_carried_yaw_does_not_move_up(self):
        q = np.array([[1., 0., 0., 0.], [np.cos(.4), 0., 0., np.sin(.4)]])
        up = rotation(q)[:, :, 2]
        np.testing.assert_array_equal(up, [[0., 0., 1.], [0., 0., 1.]])
        self.assertFalse(independent_rate(up, [0., .005])[1].any())

    def test_world_rate_is_mapped_to_actual_body(self):
        q = np.array([[np.cos(np.pi/4), 0., 0., np.sin(np.pi/4)]])
        body = rotation(q)
        np.testing.assert_allclose(body[0].T@np.array([1., 0., 0.]), [0., -1., 0.], atol=1e-12)

    def test_window_endpoints_and_midpoints(self):
        t = np.array([0., 105.4, 105.45, 105.5, 106.2, 106.25, 106.3, 133.])
        np.testing.assert_allclose(ramp_weight(t), [0., 0., .5, 1., 1., .5, 0., 0.], atol=1e-11)

    def test_reentry_after_bad_state_cannot_hide_lost_persistence(self):
        t = np.arange(101., 134., .005); good = np.ones(len(t), bool)
        good[np.argmin(abs(t-119.))] = False
        self.assertFalse(persistent_after_entry(t, good, 101.))
        self.assertTrue(persistent_after_entry(t, good, 125.))

    def test_missing_censor_metadata_is_rejected(self):
        with self.assertRaises(AssertionError): compare(dict(entry=None), dict(entry=None, right_censored=True))

    def test_projection_certificate_checks_both_active_balls(self):
        # Two radius1 balls with centres0 and(1,0,0): upper intersection circle.
        point = np.array([.5, np.sqrt(.75), 0.])
        self.assertLess(projection_certificate([.5, 2., 0.], [1., 0., 0.], point, 1., 1.), 1e-12)

    def test_feasible_nonoptimal_projection_is_rejected(self):
        with self.assertRaises(AssertionError):
            projection_certificate([.2, .1, 0.], [0., 0., 0.], [0., 0., 0.], 1., 1.)

    def test_terminal_zero_projection_is_unique_and_slew_feasible(self):
        self.assertEqual(projection_certificate([1., 0., 0.], [.01, 0., 0.], [0., 0., 0.], .01, 0.), 0.)
        with self.assertRaises(AssertionError):
            projection_certificate([1., 0., 0.], [.02, 0., 0.], [0., 0., 0.], .01, 0.)

    def test_external_tangent_singleton_needs_geometric_certificate(self):
        self.assertEqual(projection_certificate([1., 1., 0.], [2., 0., 0.], [1., 0., 0.], 1., 1.), 0.)
        with self.assertRaises(AssertionError):
            projection_certificate([1., 1., 0.], [2., 0., 0.], [1., .001, 0.], 1., 1.)


if __name__ == '__main__': unittest.main(verbosity=2)
