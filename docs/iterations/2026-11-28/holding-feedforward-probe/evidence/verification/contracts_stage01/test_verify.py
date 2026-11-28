"""Independent timing, signed-force and saved-history contracts, no campaign data."""
import unittest
import numpy as np
from verify import holding_rows, window_ids, force_reduce, trace_prefix, exact


class IndependentContracts(unittest.TestCase):
    def test_hold_has_no_entry_jump_and_releases_after_primary_state(self):
        ticks = np.arange(21106, 21129)
        native = np.column_stack([ticks*.001+k for k in range(5)])
        h, active = holding_rows(ticks, native, 'H')
        self.assertEqual(active.sum(), 20)
        np.testing.assert_array_equal(h[1], native[1])
        np.testing.assert_array_equal(h[2:21], np.tile(native[1], (19, 1)))
        np.testing.assert_array_equal(h[21:], native[21:])
        n, _ = holding_rows(ticks, native, 'N')
        self.assertTrue(exact(n, native))

    def test_active_completed_intervals_exclude_entry_include_endpoint(self):
        times = np.arange(105534, 105637)/1000
        ids = window_ids(times, 105.535, 105.635)
        self.assertEqual(len(ids), 100)
        self.assertEqual(times[ids[0]], 105.536)
        self.assertEqual(times[ids[-1]], 105.635)
        self.assertNotIn(105.636, times[ids])

    def test_signed_rejected_and_body_forces_are_not_pressure_culled(self):
        rows = np.zeros((4, 16)); rows[:, 0] = [0, 4, 2, 6]
        rows[:, 6] = 1.; rows[:, 7:10] = [[1, 0, 3], [0, 2, -1], [0, -4, 2], [5, 0, -2]]
        rows[:, 12] = [1, 1, 0, 0]
        got = force_reduce(rows, np.zeros(3))
        np.testing.assert_array_equal(got['force_all'], [6, -2, 2])
        np.testing.assert_array_equal(got['force_admitted'], [1, 2, 2])
        np.testing.assert_array_equal(got['force_rejected'], [5, -4, 0])
        np.testing.assert_array_equal(got['force_native'], [1, 0, 3])
        np.testing.assert_array_equal(got['force_body'], [5, 0, -2])
        np.testing.assert_array_equal(got['pressure_family'], [3, 0, 0, 0])
        np.testing.assert_array_equal(got['force_family'][0], [1, 2, 2])

    def test_empty_contact_set_and_invalid_tag(self):
        got = force_reduce(np.zeros((0, 16)), np.zeros(3))
        np.testing.assert_array_equal(got['force_all'], np.zeros(3))
        bad = np.zeros((1, 16)); bad[0, 0] = 7
        with self.assertRaises(AssertionError): force_reduce(bad, np.zeros(3))

    def test_contact_moment_uses_pre_state_root_and_signed_force(self):
        rows = np.zeros((1, 16)); rows[0, 0] = 6
        rows[0, 1:4] = [2, 0, 0]; rows[0, 7:10] = [0, 3, -1]
        got = force_reduce(rows, np.array([1, 0, 0]))
        np.testing.assert_array_equal(got['moment_all'], [0, 1, 3])

    def test_prefix_checks_ragged_contact_payload_not_only_state(self):
        n = {k: np.zeros((2, 1)) for k in ('control_start_time_s', 'control_end_time_s', 'hold_index',
            'substep_index', 'bridge_state_before', 'bridge_state', 'held_input', 'disturbance_world', 'friction', 'hold_completed')}
        n.update(time_s=np.array([105.530, 105.531]), contact_offsets=np.array([0, 1, 3]), contact_rows=np.ones((3, 16)))
        h = {k: v.copy() for k, v in n.items()}; h['contact_rows'][1, 7] = 2
        self.assertEqual(trace_prefix(n, h, 105.530)['completed_substeps'], 1)
        with self.assertRaises(AssertionError): trace_prefix(n, h, 105.531)


if __name__ == '__main__': unittest.main(verbosity=2)
