"""I96 opt-in gain-only causal probe; original feedback executes once.

Only the scheduled gain and its native airborne hold can change. References,
contact observer, force weights, support/rolling feedforward and sync stay native.
"""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json
import numpy as np

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i96_branch_lookup',HERE/'lookup.py')
lookup_module=importlib.util.module_from_spec(spec);spec.loader.exec_module(lookup_module)


class FeatureAdapter:
    def __init__(self,controller):
        self.controller=controller
        self.settings=json.loads((HERE/'settings.json').read_text())
        self.lookup=lookup_module.BranchGainLookup(controller.feedback.supports)
        self.native_held_gain=None
        self.pending=None

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;original=c._terrain_feedback;original_gain=c.feedback._gain
        self.pending=None
        def feedback(qref,vref,feedforward,normal,measurement,touching):
            now=float(c.plant.data.time)
            step=int(round(now/self.settings['control_dt_s']))
            active=self.settings['start_control_index']<=step<self.settings['stop_control_index']
            raw_inputs=[np.array(value,copy=True) for value in [qref,vref,feedforward,normal]]
            records=[];hold_reset=False
            if not touching and c._held is not None:
                if self.native_held_gain is None:self.native_held_gain=c._held['gain'].copy()
                # Window end restores the corresponding native hold, so the
                # scheduling intervention cannot persist through airborne rows.
                if not active:
                    c._held['gain']=self.native_held_gain.copy();hold_reset=True
            def gain_lookup(phase,loads):
                raw=original_gain(phase,loads)
                self.native_held_gain=raw.copy()
                if active:
                    used,diag=self.lookup.lookup(phase,loads,float(c.plant.data.qpos[7]),raw[0],self.settings['mode'])
                else:
                    used=raw.copy();diag=dict(mode='native_outside_window',families={})
                records.append(dict(native_gain=raw.copy(),lookup_gain=used.copy(),lookup=diag,
                    phase_rad=float(phase),loads_N=dict(loads)))
                return used
            with patch.object(c.feedback,'_gain',gain_lookup):
                command,returned=original(qref,vref,feedforward,normal,measurement,touching)
            if touching:
                if len(records)!=1:raise AssertionError('One native scheduling call required')
                record=records[0];raw=record['native_gain'].copy()
            else:
                raw=(self.native_held_gain.copy() if c._held is not None else np.array(c.ordinary['design']['K'],copy=True))
                record=dict(lookup=dict(mode='native_airborne_hold_structure',families={}),phase_rad=float(returned['effective_phase_rad']),loads_N=dict(measurement['loads_N']))
            raw[0]=c.ordinary['design']['K'][0]
            used=np.asarray(returned['K']).copy()
            for value,saved in zip([qref,vref,feedforward,normal],raw_inputs):np.testing.assert_array_equal(value,saved)
            self.pending=dict(time_s=now,control_index=step,active_window=active,touching=bool(touching),
                gain_changed=bool(not np.array_equal(raw,used)),raw_native_gain=raw,
                used_gain=used,lookup=record['lookup'],phase_rad=record['phase_rad'],
                loads_N=record['loads_N'],shaft_rad=float(c.plant.data.qpos[7]),
                native_qref=raw_inputs[0],native_vref=raw_inputs[1],native_feedforward=raw_inputs[2],
                native_normal=raw_inputs[3],error=np.asarray(returned['error']).copy(),
                used_presync_command=np.asarray(command).copy(),
                native_same_state_presync_command=np.asarray(command)+(used-raw)@returned['error'],
                native_hold_restored_outside_window=hold_reset,original_feedback_calls=1,
                estimator_or_preview_calls_added=0)
            return command,returned
        with patch.object(c,'_terrain_feedback',feedback):yield

    def finish(self,info):
        if self.pending is None:raise AssertionError('One feedback call required')
        d=dict(self.pending);d.update(final_requested_command=np.asarray(info['requested']).copy())
        return d

    def validate(self,info,xy,acceleration,diag):
        c=self.controller
        np.testing.assert_array_equal(info['feedback_gain'],diag['used_gain'])
        np.testing.assert_array_equal(info['feedback_gain'][0],c.ordinary['design']['K'][0])
        np.testing.assert_array_equal(diag['raw_native_gain'][0],info['feedback_gain'][0])
        if diag['touching']:
            native,_=self.lookup.lookup(diag['phase_rad'],diag['loads_N'],diag['shaft_rad'],
                c.ordinary['design']['K'][0],'native')
            expected,_=self.lookup.lookup(diag['phase_rad'],diag['loads_N'],diag['shaft_rad'],
                c.ordinary['design']['K'][0],self.settings['mode'] if diag['active_window'] else 'native')
            np.testing.assert_array_equal(diag['raw_native_gain'],native)
            np.testing.assert_array_equal(info['feedback_gain'],expected)
        np.testing.assert_array_equal(info['error'],diag['error'])
        np.testing.assert_array_equal(info['reference_qpos'],diag['native_qref'])
        np.testing.assert_array_equal(info['reference_qvel'],diag['native_vref'])
        np.testing.assert_array_equal(info['rolling_feedforward'],diag['native_feedforward'])
        np.testing.assert_array_equal(info['reference_quat'],c.reference_attitude(info['estimate']['normal'],acceleration))
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@info['error'],atol=1e-12,rtol=0)
        if not diag['active_window']:np.testing.assert_array_equal(diag['used_gain'],diag['raw_native_gain'])
        return dict(passed=True,scope='Only registered topology-restricted shell gain lookup; shaft row, reference, errors, force weights and feedforward native')
