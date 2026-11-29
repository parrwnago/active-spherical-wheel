"""I95 opt-in reference-effort adapter; core/native implementation unchanged."""
from contextlib import contextmanager
from unittest.mock import patch
import numpy as np
import mujoco
from spherical_wheel.reference_effort import ReferenceEffortLimiter


def native_inputs(controller, qref, vref, feedforward, normal, measurement, touching):
    """Read-only reconstruction of the current native gain/error/input algebra.

    No controller, observer or preview update; gain interpolation and quaternion
    differentiation are pure reads. Original feedback runs exactly once later.
    """
    plant, params = controller.plant, controller.params
    ordinary = controller.ordinary
    rotation = plant.data.xmat[controller.carrier_id].reshape(3,3)
    support = rotation.T@(normal if params.schedule_on_ground_normal else np.array([0.,0.,1.]))
    phase = float(np.arctan2(-support[0],support[2]))
    if touching:
        loads = dict(measurement['loads_N']); gain = controller.feedback._gain(phase,loads)
    elif controller._held is not None:
        loads = controller._held['loads']; gain = controller._held['gain'].copy()
    else:
        loads = dict(measurement['loads_N']); gain = np.array(ordinary['design']['K'],copy=True)
    gain[0] = ordinary['design']['K'][0]
    quat = plant.data.qpos[3:7]
    yaw = float(np.arctan2(2*(quat[0]*quat[3]+quat[1]*quat[2]),1-2*(quat[2]**2+quat[3]**2)))
    c,s = np.cos(yaw),np.sin(yaw); W=np.array([[c,s],[-s,c]])
    target=np.array(qref,copy=True)
    mujoco.mju_mulQuat(target[3:7],np.array(qref[3:7]),np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)]))
    target[2]=plant.data.qpos[2]
    reference=np.array(vref,copy=True);reference[2]=-float(normal[:2]@reference[:2])/max(normal[2],.2)
    error=plant.error(target,reference)
    error[:2]=W@error[:2];error[9:11]=W@error[9:11]
    error[6:9]=(error[6:9]+np.pi)%(2*np.pi)-np.pi;error[7:9]=0.
    if params.shaft_error=='free':error[6]=0.
    elif params.shaft_error=='rolling':error[6]=error[0]/controller.radius-error[4]
    if controller._yaw_error is not None and params.heading_actuation=='lqr':error[5]=controller._yaw_error
    support_torque=params.support_feedforward*controller.support_torque(normal,loads)
    command=np.asarray(ordinary['equilibrium']['u'])+np.asarray(feedforward)+support_torque-gain@error
    return command,gain,error


class FeatureAdapter:
    def __init__(self,controller):
        self.controller=controller
        self.limiter=ReferenceEffortLimiter()
        self.pending=None

    @contextmanager
    def command_context(self,velocity):
        controller=self.controller;original=controller._terrain_feedback
        self.pending=None
        def feedback(qref,vref,feedforward,normal,measurement,touching):
            native,gain,error=native_inputs(controller,qref,vref,feedforward,normal,measurement,touching)
            raw=np.array(vref[6:9],copy=True)
            used,diag=self.limiter.update(raw,gain[:,15:18],native,controller.plant.bounds,
                controller.plant.data.time,controller.plant.dt)
            vref[6:9]=used
            command,returned=original(qref,vref,feedforward,normal,measurement,touching)
            expected_error=error.copy();expected_error[15:18]+=raw-used
            np.testing.assert_array_equal(returned['K'],gain)
            np.testing.assert_allclose(returned['error'],expected_error,atol=1e-12,rtol=0)
            np.testing.assert_allclose(command,diag['projected_presync_command'],atol=1e-12,rtol=0)
            diag.update(feedback_error_max_abs_discrepancy=float(np.max(abs(returned['error']-expected_error))),
                        command_affine_max_abs_discrepancy=float(np.max(abs(command-diag['projected_presync_command']))),
                        native_reference_first_six=np.array(vref[:6],copy=True),
                        native_rolling_feedforward=np.array(feedforward,copy=True),
                        original_feedback_calls=1, observer_or_preview_calls_added=0)
            self.pending=diag
            return command,returned
        with patch.object(controller,'_terrain_feedback',feedback):yield

    def finish(self,info):
        if self.pending is None:raise AssertionError('Reference adapter requires one feedback call')
        diag=dict(self.pending)
        # Native diagnostics construct this field after feedback from the same
        # mutable vref. Restore its actual allocation-output meaning explicitly.
        info['allocation_drive_reference']=np.r_[diag['native_joint_reference_rad_s'],info['rolling_feedforward'][3:]]
        diag.update(final_requested_command=np.asarray(info['requested']).copy(),
            final_requested_within_physical_bounds=bool(np.all(abs(info['requested'])<=self.controller.plant.bounds+1e-12)),
            actual_used_joint_reference_rad_s=np.asarray(info['feedback_reference_qvel'])[6:9].copy(),
            synchronization_weights=np.asarray(info['sync_weights']).copy(),drive_fade=float(info['drive_fade']))
        np.testing.assert_array_equal(diag['actual_used_joint_reference_rad_s'],diag['used_joint_reference_rad_s'])
        return diag

    def validate(self,info,xy,acceleration,diag):
        """Pure scope/affine checks used by the result-owned candidate guard."""
        c=self.controller
        np.testing.assert_array_equal(info['reference_quat'],c.reference_attitude(info['estimate']['normal'],acceleration))
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        np.testing.assert_array_equal(info['reference_qvel'][:6],diag['native_reference_first_six'])
        np.testing.assert_array_equal(info['rolling_feedforward'],diag['native_rolling_feedforward'])
        np.testing.assert_array_equal(info['feedback_gain'][:,15:18],diag['gain_reference_columns'])
        used=np.asarray(diag['used_joint_reference_rad_s']);raw=np.asarray(diag['native_joint_reference_rad_s'])
        expected=raw.copy() if diag['scale']==1. else diag['scale']*raw
        np.testing.assert_array_equal(used,expected)
        np.testing.assert_array_equal(info['feedback_reference_qvel'][6:9],used)
        np.testing.assert_array_equal(info['reference_qvel'][6:9],used)
        np.testing.assert_array_equal(info['allocation_drive_reference'][:3],raw)
        presync=(np.asarray(info['equilibrium_command'])+np.asarray(info['rolling_feedforward'])+
                 np.asarray(info['support_command'])+np.asarray(info['lqr_command']))
        np.testing.assert_allclose(presync,diag['zero_joint_reference_command']+diag['gain_reference_columns']@used,atol=1e-12,rtol=0)
        np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@np.asarray(info['error']),atol=1e-12,rtol=0)
        return dict(passed=True,scope='Reference-only current-K headroom projection; no gain, measured-rate damping, point/normal or feedforward change.')
