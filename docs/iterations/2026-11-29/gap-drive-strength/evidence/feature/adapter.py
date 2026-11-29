"""I97 result-owned pre-sync extra torque. Native component ledgers stay native."""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json
import numpy as np

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i97_escape',HERE/'escape.py')
escape=importlib.util.module_from_spec(spec);spec.loader.exec_module(escape)


class FeatureAdapter:
    def __init__(self,controller):
        self.controller=controller
        self.settings=json.loads((HERE/'settings.json').read_text())
        self.policy=escape.EscapeTorque(self.settings,controller.weight,controller.radius,
            controller.gap_half,controller.params.gap_margin_m)
        self.pending=None

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;original=c._terrain_feedback;desired=np.asarray(velocity,float).copy()
        self.pending=None
        def feedback(qref,vref,feedforward,normal,measurement,touching):
            if self.pending is not None:raise AssertionError('One native feedback call required')
            saved=[np.array(x,copy=True) for x in [qref,vref,feedforward,normal]]
            command,returned=original(qref,vref,feedforward,normal,measurement,touching)
            data=c.plant.data
            axis=data.xmat[c.carrier_id].reshape(3,3)[:,0]
            up=data.xmat[c.plant.fork_id].reshape(3,3)[:,2]
            loads=np.array([measurement['loads_N'][name] for name in ['shell_A','shell_B','belt_A','belt_B']])
            diag=self.policy.update(data.time,desired,data.qvel[:2],loads,axis,normal,up,
                np.linalg.norm(data.qvel[3:6]),vref[6:9],data.qvel[6:9],command,c.plant.bounds)
            for x,copy in zip([qref,vref,feedforward,normal],saved):np.testing.assert_array_equal(x,copy)
            diag.update(native_qref=saved[0],native_vref=saved[1],native_feedforward=saved[2],
                native_normal=saved[3],native_gain=np.asarray(returned['K']).copy(),
                native_error=np.asarray(returned['error']).copy(),
                native_feedback_reference_qvel=np.asarray(returned['reference_qvel']).copy(),
                supplied_inferred_loads_N=loads.copy(),supplied_rim_axis_world=axis.copy(),
                supplied_body_up_world=up.copy(),measured_joint_rates_rad_s=data.qvel[6:9].copy(),
                original_feedback_calls=1,observer_or_preview_calls_added=0)
            self.pending=diag
            return diag['used_presync_command'].copy(),returned
        with patch.object(c,'_terrain_feedback',feedback):yield

    def finish(self,info):
        if self.pending is None:raise AssertionError('One native feedback required')
        diag=dict(self.pending)
        diag.update(final_requested_command=np.asarray(info['requested']).copy(),
            synchronization_weights=np.asarray(info['sync_weights']).copy(),
            drive_fade=float(info['drive_fade']))
        # E is a new sidecar term. Never hide it inside -Ke or native sync delta.
        info['extra_escape_command']=diag['extra_presync_command'].copy()
        return diag

    def validate(self,info,xy,acceleration,diag):
        c=self.controller
        np.testing.assert_array_equal(info['reference_qpos'],diag['native_qref'])
        np.testing.assert_array_equal(info['reference_qvel'],diag['native_vref'])
        np.testing.assert_array_equal(info['feedback_reference_qvel'],diag['native_feedback_reference_qvel'])
        np.testing.assert_array_equal(info['feedback_gain'],diag['native_gain'])
        np.testing.assert_array_equal(info['error'],diag['native_error'])
        np.testing.assert_array_equal(info['rolling_feedforward'],diag['native_feedforward'])
        np.testing.assert_array_equal(info['reference_quat'],c.reference_attitude(info['estimate']['normal'],acceleration))
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        native=(np.asarray(info['equilibrium_command'])+info['rolling_feedforward']+
            info['support_command']+info['lqr_command'])
        np.testing.assert_allclose(native,diag['native_presync_command'],atol=1e-12,rtol=0)
        np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@info['error'],atol=1e-12,rtol=0)
        extra=np.asarray(diag['extra_presync_command'])
        budget=self.settings['extra_cap_fraction']*c.plant.bounds[:3]
        error=np.asarray(diag['native_vref'])[6:9]-diag['measured_joint_rates_rad_s']
        np.testing.assert_array_equal(diag['joint_rate_error_rad_s'],error)
        pd=budget*np.tanh(error/self.settings['tracking_error_scale_rad_s'])
        np.testing.assert_array_equal(diag['instantaneous_pd_torque_Nm'],pd)
        if diag['mode']=='drive':
            envelope=escape.quintic((diag['control_index']-diag['pulse_start_control_index'])*self.settings['control_dt_s']/self.settings['rise_s'])
            target=envelope*pd
        elif diag['mode']=='return':
            envelope=1.-escape.quintic((diag['control_index']-diag['return_start_control_index'])*self.settings['control_dt_s']/self.settings['return_s'])
            target=envelope*np.asarray(diag['return_origin_torque_Nm'])
        else:target=np.zeros(3)
        np.testing.assert_array_equal(diag['ramped_target_torque_Nm'],target)
        rate=self.settings['slew_quintic_factor']*budget/self.settings['rise_s']
        previous=np.asarray(diag['previous_extra_torque_Nm'])
        smooth=previous+np.clip(target-previous,-rate*self.settings['control_dt_s'],rate*self.settings['control_dt_s'])
        np.testing.assert_array_equal(diag['slew_limited_torque_Nm'],smooth)
        if diag['native_presync_feasible']:
            expected=np.clip(smooth,np.maximum(-budget,-c.plant.bounds[:3]-diag['native_presync_command'][:3]),
                np.minimum(budget,c.plant.bounds[:3]-diag['native_presync_command'][:3]))
        else:expected=np.zeros(3)
        np.testing.assert_allclose(extra[:3],expected,atol=1e-14,rtol=0)
        np.testing.assert_array_equal(extra[3:],np.zeros(2))
        np.testing.assert_allclose(diag['used_presync_command'],native+extra,atol=1e-12,rtol=0)
        ledger=native+extra
        for key in ['transition_command_delta','heading_command','fade_command_delta']:ledger=ledger+np.asarray(info[key])
        np.testing.assert_allclose(info['requested'],ledger,atol=1e-12,rtol=0)
        if diag['native_presync_feasible']:
            assert np.all(abs(diag['used_presync_command'])<=c.plant.bounds+1e-12)
        else:np.testing.assert_array_equal(extra,np.zeros(5))
        assert np.all(abs(extra[:3])<=diag['extra_budget_Nm']+1e-12)
        return dict(passed=True,scope='Native reference/gain/error/feedforward unchanged; explicit bounded extra pre-sync torque, followed by native synchronization/fade/clipping')
