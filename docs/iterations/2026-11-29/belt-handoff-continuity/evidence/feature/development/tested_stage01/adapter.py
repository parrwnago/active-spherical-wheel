"""Post-native I108 adapter; raw native components remain independently visible."""
from contextlib import nullcontext
from pathlib import Path
import importlib.util
import json
import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('i108_belt_handoff_policy', HERE/'handoff.py')
policy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(policy)

PRESERVED = ('equilibrium_command', 'rolling_feedforward', 'support_command',
             'lqr_command', 'transition_command_delta', 'heading_command',
             'fade_command_delta', 'feedback_gain', 'error', 'reference_qpos',
             'reference_qvel', 'feedback_reference_qvel', 'reference_quat', 'sync_weights')


class FeatureAdapter:
    def __init__(self, controller):
        self.controller = controller
        self.settings = json.loads((HERE/'settings.json').read_text())
        if self.settings['protected_command_index'] != 4 or self.settings['protected_belt_name'] != 'belt_B':
            raise ValueError('I108 protects only belt B / command4')
        self.policy = policy.BeltHandoff(self.settings)
        self.preserved = None

    def reset(self):
        self.policy.reset()
        self.preserved = None

    def command_context(self, velocity):
        return nullcontext()

    def finish(self, applied, info):
        c = self.controller
        native_requested = np.asarray(info['requested']).copy()
        native_applied = np.asarray(applied).copy()
        native_clipping = np.asarray(info['clipping_command_delta']).copy()
        previous = np.asarray(c.plant.last_input).copy()
        if any(x.shape != (5,) or not np.all(np.isfinite(x)) for x in
               (native_requested, native_applied, native_clipping, previous)):
            raise ValueError('Five finite native/actual-input commands required')
        np.testing.assert_array_equal(native_applied, np.clip(native_requested, -c.plant.bounds, c.plant.bounds))
        self.preserved = {key: np.asarray(info[key]).copy() for key in PRESERVED}
        loads = info['measurement']['loads_N']
        names = ('shell_A', 'shell_B', 'belt_A', 'belt_B')
        load_vector = np.array([loads[name] for name in names], float)
        if not np.all(np.isfinite(load_vector)) or np.any(load_vector < 0):
            raise ValueError('Finite nonnegative inferred support loads required')
        total = float(np.sum(load_vector))
        fraction = float(load_vector[3]/total) if total > 0 else 0.
        candidates = [x for x in c._sync['targets'] if x['name'] == 'belt_B']
        if len(candidates) > 1:
            raise ValueError('Duplicate belt B preview targets')
        target = candidates[0] if candidates else None
        d = self.policy.update(c.plant.data.time, native_applied[4], previous[4],
            float(c.plant.bounds[4]), fraction, float(info['sync_weights'][4]), target)
        used_requested, used_applied = native_requested.copy(), native_applied.copy()
        if d['enabled']:
            used_requested[4], used_applied[4] = d['used_B'], d['used_B']
        delta = used_requested-native_requested
        used_clipping = native_clipping.copy()
        if d['enabled']:
            used_clipping[4] = used_applied[4]-used_requested[4]
        info['requested'] = used_requested.copy()
        info['clipping_command_delta'] = used_clipping.copy()
        info['belt_handoff_command_delta'] = delta.copy()
        d.update(native_requested=native_requested, native_applied=native_applied,
            native_clipping=native_clipping, previous_applied=previous,
            used_requested=used_requested.copy(), used_applied=used_applied.copy(),
            used_clipping=used_clipping.copy(), handoff_command_delta=delta.copy(),
            actual_input_delta=used_applied-native_applied,
            inferred_loads_N=load_vector, native_components_modified=False,
            additional_observer_calls=0, additional_preview_calls=0,
            additional_model_or_truth_queries=0)
        return used_applied, info, d

    def validate(self, info, xy, acceleration, d):
        c = self.controller
        for key, expected in self.preserved.items():
            np.testing.assert_array_equal(info[key], expected)
        for key in ('native_requested', 'native_applied', 'native_clipping', 'previous_applied',
                    'used_requested', 'used_applied', 'used_clipping', 'handoff_command_delta'):
            if np.asarray(d[key]).shape != (5,):
                raise AssertionError('One five-channel diagnostic required')
        np.testing.assert_array_equal(d['used_requested'][:4], d['native_requested'][:4])
        np.testing.assert_array_equal(d['used_applied'][:4], d['native_applied'][:4])
        np.testing.assert_array_equal(d['used_clipping'][:4], d['native_clipping'][:4])
        np.testing.assert_array_equal(d['handoff_command_delta'][:4], np.zeros(4))
        np.testing.assert_array_equal(info['requested'], d['used_requested'])
        np.testing.assert_array_equal(info['clipping_command_delta'], d['used_clipping'])
        np.testing.assert_array_equal(d['used_applied'], np.clip(info['requested'], -c.plant.bounds, c.plant.bounds))
        np.testing.assert_allclose(info['requested'], d['native_requested']+d['handoff_command_delta'], atol=1e-12, rtol=0)
        np.testing.assert_array_equal(info['belt_handoff_command_delta'], d['handoff_command_delta'])
        native = sum(np.asarray(info[key]) for key in PRESERVED[:7])
        np.testing.assert_allclose(native, d['native_requested'], atol=1e-12, rtol=0)
        np.testing.assert_allclose(d['native_applied'], np.clip(native, -c.plant.bounds, c.plant.bounds), atol=1e-12, rtol=0)
        if d['enabled']:
            if abs(d['used_B']-d['previous_applied_B']) > d['slew_step_limit_m_s']+1e-12:
                raise AssertionError('Actual preceding-input slew bound violated')
            assert d['interval_lower_B']-1e-12 <= d['used_B'] <= d['interval_upper_B']+1e-12
            expected = float(np.clip(d['desired_B'], d['interval_lower_B'], d['interval_upper_B']))
            assert expected == d['used_B']
            assert abs(d['alpha_after']-d['alpha_before']) <= d['alpha_step_limit']+1e-12
            if d['matching_available']:
                expected = (1.-d['alpha_after'])*d['matching_B']+d['alpha_after']*d['native_applied_B']
                assert expected == d['desired_B']
            else:
                assert d['desired_B'] == d['native_applied_B']
        else:
            for used, original in [('used_requested','native_requested'), ('used_applied','native_applied'), ('used_clipping','native_clipping')]:
                assert np.asarray(d[used]).tobytes() == np.asarray(d[original]).tobytes()
            assert d['alpha_after'] == 0.
        return dict(passed=True, scope='Only final belt-B requested/applied output transformed after original native consumers; declared matching/load-weight/slew candidate, not unchanged native control.')
