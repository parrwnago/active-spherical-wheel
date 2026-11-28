"""Prospective I87 scoring contracts; no physics or new campaign arrays."""
from pathlib import Path
import json
import unittest
import numpy as np
from evaluate import decide, persistent_recovery, assessment_raw, section_masks, policy_checks


class EvaluationContracts(unittest.TestCase):
    def setUp(self):
        self.d = json.loads(Path(__file__).with_name('definitions.json').read_text())
        self.n = {key: 1. for key in self.d['nonregression']}
        section = {key: 1. for key in self.d['turn_sections']['gates']}
        self.n.update(entry_s=117.675, persistent=True, clipping_each_s=[0.]*5,
                      clipping_any_s=0., sections=[dict(section) for _ in range(4)])
        self.c = dict(self.n, entry_s=116.675, sections=[dict(section) for _ in range(4)])

    def test_primary_benefit_and_uninterrupted_persistence_required(self):
        self.assertTrue(decide(self.n, self.c, {'valid': True}, .001, self.d)['passed'])
        self.c['entry_s'] = 116.680
        self.assertFalse(decide(self.n, self.c, {'valid': True}, .001, self.d)['passed'])
        ledger = dict(primary=dict(entry_s=110., first_later_bad_state_s=113.),
                      last_good_tail=dict(sustained_through_end=True, start_s=120.))
        self.assertFalse(persistent_recovery(ledger))
        ledger['primary']['first_later_bad_state_s'] = None
        ledger['last_good_tail']['start_s'] = 110.
        self.assertTrue(persistent_recovery(ledger))

    def test_local_gain_or_null_action_cannot_repair_primary_failure(self):
        self.c.update(entry_s=118., focus_spatial_velocity_peak_m_s=0.)
        self.assertFalse(decide(self.n, self.c, {'valid': True}, .1, self.d)['passed'])
        self.c['entry_s'] = 116.675
        self.assertFalse(decide(self.n, self.c, {'valid': True}, 0., self.d)['passed'])

    def test_one_turn_section_regression_cannot_hide_behind_full_run_max(self):
        self.c['sections'][3]['global_path_peak_m'] = 1.051
        d = decide(self.n, self.c, {'valid': True}, .001, self.d)
        failed = [row['name'] for row in d['checks'] if not row['passed']]
        self.assertEqual(failed, ['section3_global_path_peak_m'])

    def test_reference_boundary_excludes_truth_nans_and_retains_native_rule(self):
        keys = ['time_s', 'exact_qpos', 'exact_qvel', 'exact_reference_quat',
            'exact_reference_xy', 'exact_reference_velocity_m_s', 'exact_requested',
            'exact_applied', 'exact_previous_applied', 'exact_input_bounds', 'command_held_after_row']
        raw = {key: np.zeros(1) for key in keys}
        raw['truth_patch_points_m'] = np.array([np.nan])
        native = np.array([[1., 0., 0., 0.]])
        selected = assessment_raw(raw, native)
        self.assertEqual(set(selected), set(keys))
        self.assertIs(selected['exact_reference_quat'], native)
        self.assertTrue(all(np.isfinite(v).all() for v in selected.values()))

    def test_nominal_section_boundaries_partition_instead_of_double_counting(self):
        u = np.array([0., .249, .25, .5, .75, 1.])
        masks = section_masks(u, np.ones(6, bool), [0., .25, .5, .75, 1.])
        np.testing.assert_array_equal(np.sum(masks, axis=0), np.ones(6))
        self.assertEqual([int(m.sum()) for m in masks], [2, 1, 1, 2])

    def test_rate_only_guards_body_frame_other_references_and_inactive_output(self):
        t = np.array([105.0, 105.5, 106.2, 106.5])
        q = np.tile([1., 0., 0., 0.], (4, 1))
        v = np.zeros((4, 9)); v[:, 2] = .03
        world = np.array([[0., 0., 0.], [.2, 0., 0.], [.1, 0., 0.], [0., 0., 0.]])
        # A known actual +90-degree world yaw maps world+x to body-y.
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        body = np.array([[0., 0., 0.], [0., -.2, 0.], [0., -.1, 0.], [0., 0., 0.]])
        feedback = v.copy(); feedback[:, 3:6] = body
        raw = dict(time_s=t, exact_reference_quat=q,
                   exact_feedback_reference_qvel=feedback, exact_qpos=np.zeros((4, 10)))
        sidecar = dict(time_s=t, native_reference_quat=q.copy(), changed_reference_quat=q.copy(),
            rate_world_rad_s=world, rate_body_rad_s=body,
            feedback_reference_qvel=feedback.copy(), native_feedback_reference_qvel=v,
            window_weight=np.array([0., 1., 1., 0.]))
        rotate = lambda _: np.tile(rotation, (4, 1, 1))
        self.assertTrue(all(policy_checks(raw, sidecar, 'R', self.d, rotate).values()))
        sidecar['feedback_reference_qvel'][1, 2] += .001
        self.assertFalse(policy_checks(raw, sidecar, 'R', self.d, rotate)['R_nonangular_reference_unmodified'])
        sidecar['feedback_reference_qvel'] = feedback.copy()
        sidecar['rate_body_rad_s'][0, 0] = .1
        self.assertFalse(policy_checks(raw, sidecar, 'R', self.d, rotate)['R_inactive_rate_zero'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
