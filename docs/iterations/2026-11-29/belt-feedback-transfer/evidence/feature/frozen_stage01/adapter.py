"""I100 opt-in command-output intervention; native LQR ledger stays -K e.

Only belt-B feedback is removed during the registered clock interval. Native
incoming-drive preparation, fade/clipping and every native feedback input stay
live. A nonzero pre-sync delta need not survive preview or final clipping.
"""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json
import numpy as np
HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i100_mask',HERE/'mask.py')
mask=importlib.util.module_from_spec(spec);spec.loader.exec_module(mask)


class FeatureAdapter:
    def __init__(self,controller):
        self.controller=controller
        self.settings=json.loads((HERE/'settings.json').read_text())
        self.pending=None

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;original=c._terrain_feedback;self.pending=None
        def feedback(qref,vref,feedforward,normal,measurement,touching):
            if self.pending is not None:raise AssertionError('One native feedback call required')
            saved=[np.array(x,copy=True) for x in [qref,vref,feedforward,normal]]
            native,returned=original(qref,vref,feedforward,normal,measurement,touching)
            gain=np.asarray(returned['K']).copy();error=np.asarray(returned['error']).copy()
            lqr=-gain@error
            diag=mask.cancel_belt_feedback(native,lqr,c.plant.data.time,self.settings)
            for value,copy in zip([qref,vref,feedforward,normal],saved):np.testing.assert_array_equal(value,copy)
            diag.update(native_qref=saved[0],native_vref=saved[1],native_feedforward=saved[2],
                native_normal=saved[3],native_gain=gain,native_error=error,
                native_feedback_reference_qvel=np.asarray(returned['reference_qvel']).copy(),
                native_support_command=np.asarray(returned['support_torque']).copy(),
                touching=bool(touching),inferred_loads_N=dict(measurement['loads_N']),
                original_feedback_calls=1,observer_or_preview_calls_added=0)
            self.pending=diag
            return diag['used_presync_command'].copy(),returned
        with patch.object(c,'_terrain_feedback',feedback):yield

    def finish(self,info):
        if self.pending is None:raise AssertionError('One native feedback required')
        c=self.controller;d=dict(self.pending)
        weights=np.asarray(info['sync_weights']).copy()
        sync_commands=np.asarray(c._sync['commands']).copy()
        post_sync=(1.-weights)*d['used_presync_command']+weights*sync_commands
        same_preview_native=(1.-weights)*d['native_presync_command']+weights*sync_commands
        post_heading=post_sync+np.asarray(info['heading_command'])
        post_fade=post_heading+np.asarray(info['fade_command_delta'])
        requested=np.asarray(info['requested']).copy()
        d.update(synchronization_weights=weights,recorded_preview_commands=sync_commands,
            recorded_transition_delta=np.asarray(info['transition_command_delta']).copy(),
            post_sync_command=post_sync,same_recorded_preview_native_command=same_preview_native,
            effective_feedback_mask_delta_after_sync=(1.-weights)*d['feedback_mask_delta'],
            post_heading_command=post_heading,post_fade_command=post_fade,
            final_requested_command=requested,
            final_applied_from_native_clip=np.clip(requested,-c.plant.bounds,c.plant.bounds),
            recorded_clipping_delta=np.asarray(info['clipping_command_delta']).copy(),
            drive_fade=float(info['drive_fade']),
            preview_algebra_scope='Recorded same-state preview target/weight held fixed for this algebra; no second preview or physical counterfactual replay.')
        info['belt_feedback_mask_delta']=d['feedback_mask_delta'].copy()
        return d

    def validate(self,info,xy,acceleration,diag):
        c=self.controller
        for name,key in [('reference_qpos','native_qref'),('reference_qvel','native_vref'),
                         ('feedback_reference_qvel','native_feedback_reference_qvel'),
                         ('feedback_gain','native_gain'),('error','native_error'),
                         ('rolling_feedforward','native_feedforward'),('support_command','native_support_command')]:
            np.testing.assert_array_equal(info[name],diag[key])
        np.testing.assert_array_equal(info['reference_quat'],c.reference_attitude(info['estimate']['normal'],acceleration))
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        lqr=-np.asarray(info['feedback_gain'])@np.asarray(info['error'])
        np.testing.assert_array_equal(info['lqr_command'],lqr)
        np.testing.assert_array_equal(diag['native_lqr_command'],lqr)
        native=np.asarray(info['equilibrium_command'])+info['rolling_feedforward']+info['support_command']+lqr
        np.testing.assert_allclose(diag['native_presync_command'],native,atol=1e-12,rtol=0)
        expected=mask.cancel_belt_feedback(diag['native_presync_command'],lqr,diag['time_s'],self.settings)
        for key in ['control_index','active_window','feedback_value_changed']:assert diag[key]==expected[key]
        for key in ['feedback_mask_delta','extra_presync_command','used_presync_command']:
            np.testing.assert_array_equal(diag[key],expected[key])
        delta=np.asarray(diag['feedback_mask_delta']);assert not np.any(delta[:4])
        np.testing.assert_array_equal(diag['used_presync_command'][:4],diag['native_presync_command'][:4])
        if diag['active_window']:
            baseline=np.asarray(info['equilibrium_command'])+info['rolling_feedforward']+info['support_command']
            np.testing.assert_allclose(diag['used_presync_command'][4],baseline[4],atol=1e-12,rtol=0)
        else:
            assert np.asarray(diag['used_presync_command']).tobytes()==np.asarray(diag['native_presync_command']).tobytes()
        np.testing.assert_allclose(diag['post_sync_command'],diag['used_presync_command']+info['transition_command_delta'],atol=1e-12,rtol=0)
        ledger=native+delta
        for key in ['transition_command_delta','heading_command','fade_command_delta']:ledger+=np.asarray(info[key])
        np.testing.assert_allclose(info['requested'],ledger,atol=1e-12,rtol=0)
        np.testing.assert_allclose(diag['post_fade_command'],info['requested'],atol=1e-12,rtol=0)
        np.testing.assert_array_equal(diag['final_applied_from_native_clip'],np.clip(info['requested'],-c.plant.bounds,c.plant.bounds))
        np.testing.assert_allclose(info['requested']+info['clipping_command_delta'],diag['final_applied_from_native_clip'],atol=1e-12,rtol=0)
        return dict(passed=True,scope='Only registered clock-gated belt-B LQR-output cancellation before native sync; exact native targets/gains/error/FF/support/observer retained; actual preview/fade/clipping remain live.')
