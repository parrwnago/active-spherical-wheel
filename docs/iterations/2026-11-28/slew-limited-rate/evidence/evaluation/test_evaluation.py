"""Prospective I88 scoring contracts; no physics or new campaign arrays."""
from pathlib import Path
import json
import unittest
import numpy as np
from evaluate import decide, persistent_recovery, assessment_raw, section_masks, policy_checks, terminal_summary


class EvaluationContracts(unittest.TestCase):
    def setUp(self):
        self.d = json.loads(Path(__file__).with_name('definitions.json').read_text())
        self.n = {key: 1. for key in self.d['nonregression']}
        section = {key: 1. for key in self.d['turn_sections']['gates']}
        self.n.update(entry_s=117.675, persistent=True, terminal_world_z_abs_peak_rad_s=.1, clipping_each_s=[0.]*5,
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

    def test_terminal_spin_regression_cannot_hide_behind_common_earlier_peak(self):
        self.c['terminal_world_z_abs_peak_rad_s'] = .105
        self.assertTrue(decide(self.n, self.c, {'valid': True}, .001, self.d)['passed'])
        self.c['terminal_world_z_abs_peak_rad_s'] = .10501
        decision = decide(self.n, self.c, {'valid': True}, .001, self.d)
        self.assertEqual([x['name'] for x in decision['checks'] if not x['passed']],
                         ['terminal_world_z_spin_nonregression'])
        self.n['terminal_world_z_abs_peak_rad_s'] = .2
        self.c['terminal_world_z_abs_peak_rad_s'] = .21
        self.assertTrue(decide(self.n, self.c, {'valid': True}, .001, self.d)['passed'])

    def test_terminal_complete_sampling_and_strict_spin_are_separate(self):
        t = np.arange(401)*.005+131.
        raw = dict(exact_qpos=np.zeros((401, 10)), exact_reference_xy=np.zeros((401, 2)))
        signals = dict(time_s=t, xy_speed_m_s=np.zeros(401), own_up_error_deg=np.zeros(401),
            world_z_rate_rad_s=np.full(401, .1), absolute_tilt_deg=np.zeros(401))
        report, metrics = terminal_summary(raw, signals, self.d)
        self.assertTrue(report['complete'])
        self.assertFalse(report['strict_four_condition_settled'])
        self.assertEqual(metrics['terminal_world_z_abs_peak_rad_s'], .1)
        signals['time_s'] = signals['time_s'][:-1]
        report, metrics = terminal_summary(raw, signals, self.d)
        self.assertFalse(report['complete'])
        self.assertEqual(metrics, {})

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
        self.assertTrue(all(policy_checks(raw, sidecar, 'S', self.d, rotate).values()))
        sidecar['feedback_reference_qvel'][1, 2] += .001
        self.assertFalse(policy_checks(raw, sidecar, 'S', self.d, rotate)['S_nonangular_reference_unmodified'])
        sidecar['feedback_reference_qvel'] = feedback.copy()
        sidecar['rate_body_rad_s'][0, 0] = .1
        self.assertFalse(policy_checks(raw, sidecar, 'S', self.d, rotate)['S_inactive_rate_zero'])

    def test_final_world_slew_guard_covers_release_jump_even_when_rate_cap_passes(self):
        t = np.array([105.4, 105.405, 106.295, 106.3])
        q = np.tile([1., 0., 0., 0.], (4, 1))
        native = np.zeros((4, 9))
        world = np.array([[0., 0., 0.], [.01, 0., 0.], [.01, 0., 0.], [0., 0., 0.]])
        feedback = native.copy(); feedback[:, 3:6] = world
        raw = dict(time_s=t, exact_reference_quat=q, exact_feedback_reference_qvel=feedback,
                   exact_qpos=np.zeros((4, 10)))
        sidecar = dict(time_s=t, native_reference_quat=q.copy(), changed_reference_quat=q.copy(),
            rate_world_rad_s=world.copy(), rate_body_rad_s=world.copy(), feedback_reference_qvel=feedback.copy(),
            native_feedback_reference_qvel=native, window_weight=np.array([0., 1., 1., 0.]))
        rotate = lambda _: np.tile(np.eye(3), (4, 1, 1))
        self.assertTrue(all(policy_checks(raw, sidecar, 'S', self.d, rotate).values()))
        # A capped, finite reference can still jump too quickly to zero on release.
        sidecar['rate_world_rad_s'][2, 0] = .1
        sidecar['rate_body_rad_s'][2, 0] = .1
        sidecar['feedback_reference_qvel'][2, 3] = .1
        raw['exact_feedback_reference_qvel'] = sidecar['feedback_reference_qvel'].copy()
        checks = policy_checks(raw, sidecar, 'S', self.d, rotate)
        self.assertTrue(checks['S_bounded_rate'])
        self.assertFalse(checks['S_world_rate_slew_bounded'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
