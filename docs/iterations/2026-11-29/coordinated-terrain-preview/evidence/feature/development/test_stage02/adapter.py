"""I111 opt-in whole-tilt/rate/rolling coordination; native LQR law retained."""
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch
import copy
import importlib.util
import json
import numpy as np
import mujoco
from spherical_wheel.tilt_reference import TiltReference,TiltReferenceSettings

HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('i111_reference_math',HERE/'reference_math.py');math=importlib.util.module_from_spec(s);s.loader.exec_module(math)


def clone_records(records):
    return [{k:(v.copy() if isinstance(v,np.ndarray) else copy.deepcopy(v)) for k,v in record.items()} for record in records]


def native_error(controller,qref,vref,normal):
    """Same-state raw error algebra only; no feedback/controller state update."""
    c=controller;p=c.plant;q=p.data.qpos;target=np.asarray(qref).copy();v=np.asarray(vref).copy()
    yaw=float(np.arctan2(2*(q[3]*q[6]+q[4]*q[5]),1-2*(q[5]**2+q[6]**2)))
    target[3:7]=math.qmul(target[3:7],[np.cos(yaw/2),0.,0.,np.sin(yaw/2)]);target[2]=q[2]
    v[2]=-float(normal[:2]@v[:2])/max(normal[2],.2)
    error=p.error(target,v);co,si=np.cos(yaw),np.sin(yaw);rotate=np.array([[co,si],[-si,co]])
    error[:2]=rotate@error[:2];error[9:11]=rotate@error[9:11];error[6:9]=(error[6:9]+np.pi)%(2*np.pi)-np.pi;error[7:9]=0.
    if c.params.shaft_error=='free':error[6]=0.
    elif c.params.shaft_error=='rolling':error[6]=error[0]/c.radius-error[4]
    if c._yaw_error is not None and c.params.heading_actuation=='lqr':error[5]=c._yaw_error
    return error,v


class FeatureAdapter:
    def __init__(self,controller,variant,ideal_provider=None):
        self.controller=controller;self.variant=str(variant);self.settings=json.loads((HERE/'settings.json').read_text())
        if self.variant not in ['C','P'] or (self.variant=='C' and ideal_provider is not None) or (self.variant=='P' and not callable(ideal_provider)):
            raise ValueError('C has no ideal provider; P requires one explicit callable')
        if controller._tilt_reference is not None:raise ValueError('I111 private generator requires native tilt shaping disabled')
        if controller.params.rolling_allocation!='least_squares':raise ValueError('Exact native least-squares upstream reference required')
        if controller.params.max_lean_deg!=self.settings['max_tilt_deg']:raise ValueError('Native tilt cap changed')
        self.ideal_provider=ideal_provider;cfg=self.settings
        self.reference=TiltReference(TiltReferenceSettings(cfg['time_constant_s'],cfg['max_rate_deg_s'],cfg['activation_time_s'],True),np.radians(cfg['max_tilt_deg']))
        self.pending=None;self.records=None;self.record_calls=0;self.feedback_calls=0

    def reset(self):
        self.reference.reset();self.pending=None;self.records=None

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;original_records=c.locator.records;original_feedback=c._terrain_feedback
        self.pending=None;self.records=None;self.record_calls=self.feedback_calls=0
        def records(*args,**kwargs):
            self.record_calls+=1
            if self.record_calls!=1:raise AssertionError('One native locator call required')
            value=original_records(*args,**kwargs);self.records=clone_records(value);return value
        def feedback(qref,vref,ff,normal,measurement,touching):
            self.feedback_calls+=1
            if self.feedback_calls!=1 or self.records is None:raise AssertionError('One feedback after original locator required')
            self.pending=self._coordinate(qref,vref,ff,normal,measurement,touching)
            command,returned=original_feedback(qref,vref,ff,normal,measurement,touching)
            d=self.pending;gain=np.asarray(returned['K']).copy();error=np.asarray(returned['error']).copy()
            raw_error,raw_feedback_vref=native_error(c,d['raw_native_reference_qpos'],d['raw_native_reference_qvel'],normal)
            d.update(native_gain=gain,raw_native_error=raw_error,raw_native_feedback_reference_qvel=raw_feedback_vref,
                used_error=error,used_feedback_reference_qvel=np.asarray(returned['reference_qvel']).copy(),
                holding_command=np.asarray(returned['support_torque']).copy(),
                raw_presync_shadow=np.asarray(c.ordinary['equilibrium']['u'])+d['raw_native_rolling_feedforward']+returned['support_torque']-gain@raw_error,
                used_presync_command=np.asarray(command).copy(),held_after=copy.deepcopy(c._held))
            return command,returned
        with patch.object(c.locator,'records',records),patch.object(c,'_terrain_feedback',feedback):yield
        if self.feedback_calls!=1 or self.record_calls!=1:raise AssertionError('Original pure-state consumers must run once')

    def _coordinate(self,qref,vref,ff,normal,measurement,touching):
        c=self.controller;p=c.plant;cfg=self.settings;eq=np.asarray(c.ordinary['equilibrium']['qpos'][3:7]).copy()
        rawq=np.asarray(qref).copy();rawv=np.asarray(vref).copy();rawff=np.asarray(ff).copy();native_theta=math.native_theta(eq,rawq[3:7])
        pair=None;contrast_raw=np.zeros(2);contrast=np.zeros(2)
        if self.variant=='P':
            pair=self.ideal_provider(float(p.data.time),cfg['preview_lead_s'])
            current=math.terrain_theta(pair['current_normal'],c.lean_factor,c.params.lean_gain,np.radians(cfg['max_tilt_deg']))
            future=math.terrain_theta(pair['future_normal'],c.lean_factor,c.params.lean_gain,np.radians(cfg['max_tilt_deg']))
            contrast_raw=future-current;contrast=math.project_disk(contrast_raw,np.radians(cfg['preview_contrast_limit_deg']))
        raw_theta=(native_theta.copy() if np.linalg.norm(contrast)==0.
                   else math.project_disk(native_theta+contrast,np.radians(cfg['max_tilt_deg'])))
        before=self.reference.state_dict();generator=self.reference.update(raw_theta,float(p.data.time));after=self.reference.state_dict()
        actual_rotation=p.data.xmat[p.fork_id].reshape(3,3).copy()
        rates=math.minimal_up_rate(generator['q_tilt'],generator['angular_velocity_equilibrium_rad_s'],eq,actual_rotation)
        qref[3:7]=math.qmul(eq,generator['q_tilt']);vref[3:6]=rates['omega_body']
        rows=[];jrot=[];export=clone_records(self.records)
        for record in export:
            J=np.zeros((3,p.model.nv));mujoco.mj_jac(p.model,p.data,J,None,record['pos'],record['body'])
            row=np.zeros((2,5));row[:,:3]=J[:2,6:9]
            record['body_name']=mujoco.mj_id2name(p.model,mujoco.mjtObj.mjOBJ_BODY,record['body'])
            record['geom_name']=mujoco.mj_id2name(p.model,mujoco.mjtObj.mjOBJ_GEOM,record['geom'])
            if record['name'].startswith('belt_'):
                which=3 if record['name'].startswith('belt_A') else 4
                axis=p.data.geom_xmat[record['geom']].reshape(3,3)[:,1].copy();row[:,which]=axis[:2];record['belt_axis_world']=axis
            rows.append(row);jrot.append(J[:2,3:6].copy())
        allocation=math.allocate(rows,jrot,vref[:2],rates['omega_body'],cfg)
        held_before=copy.deepcopy(c._held)
        if not rows:
            drive=np.zeros(5) if c._held is None else np.r_[c._held['vref'][6:9],c._held['feedforward'][3:5]]
            allocation.update(drive=drive.copy(),mode='dropout_hold_used_cache' if c._held is not None else 'no_contact_zero_drive',bounded_fallback=False,solver_success=True,
                active_bounds=np.isclose(abs(drive),allocation['bounds'],atol=1e-9,rtol=0))
        else:drive=allocation['drive']
        vref[6:9]=drive[:3];ff[:3]=0.;ff[3:5]=drive[3:]
        generator.update(native_theta_rad=native_theta,map_pair=copy.deepcopy(pair),map_contrast_raw_rad=contrast_raw,map_contrast_rad=contrast,
            preview_contrast_norm_rad=float(np.linalg.norm(contrast)),
            input_tilt_projection_active=bool(np.linalg.norm(native_theta+contrast)>np.radians(cfg['max_tilt_deg'])),
            contrast_projection_active=bool(np.linalg.norm(contrast_raw)>np.radians(cfg['preview_contrast_limit_deg'])),
            state_before=before,state_after=after,**rates)
        return dict(variant=self.variant,time_s=float(p.data.time),control_index=int(round(p.data.time/cfg['control_dt_s'])),
            coordination_numerical_valid=bool(allocation['solver_success']),
            raw_native_reference_qpos=rawq,raw_native_reference_qvel=rawv,raw_native_reference_quat=rawq[3:7].copy(),
            raw_native_rolling_feedforward=rawff,used_reference_qpos=np.asarray(qref).copy(),used_reference_qvel=np.asarray(vref).copy(),
            used_reference_quat=np.asarray(qref[3:7]).copy(),used_rolling_feedforward=np.asarray(ff).copy(),
            holding_normal=np.asarray(normal).copy(),measurement_loads_N=copy.deepcopy(measurement['loads_N']),touching=bool(touching),
            current_inferred_records=export,reference_generator=generator,allocation=allocation,held_before=held_before,
            additional_model_jacobian_queries=len(export),additional_observer_calls=0,additional_preview_calls=0,
            ideal_pair_queries_this_command=1 if self.variant=='P' else 0,
            raw_scope='Raw incoming upstream references and raw error are same-state candidate-history diagnostics, not an independent N rollout.',
            rate_scope='Minimal desired-up angular rate; carried actual yaw rate/spin about desired-up excluded by free-heading convention.',
            feasibility_scope='Kinematic rolling coordination with numerical reference bounds, not a dynamically feasible motion/stability certificate.')

    def finish(self,applied,info):
        if self.pending is None:raise AssertionError('Reference coordination ledger missing')
        d=self.pending;c=self.controller
        info['reference_quat']=d['used_reference_quat'].copy()
        info['allocation_drive_reference']=np.r_[d['used_reference_qvel'][6:9],d['used_rolling_feedforward'][3:5]]
        info['coordinated_reference_numerically_valid']=d['coordination_numerical_valid']
        d.update(actual_requested=np.asarray(info['requested']).copy(),actual_applied=np.asarray(applied).copy(),
            actual_clipping_delta=np.asarray(info['clipping_command_delta']).copy(),
            original_locator_calls=self.record_calls,original_feedback_calls=self.feedback_calls,
            used_vref_after_command=np.asarray(c._vref).copy(),final_heading_command=np.asarray(info['heading_command']).copy(),
            current_native_control_normal=np.asarray(info['estimate']['normal']).copy(),
            normal_role='Current native20ms/200ms filtered control normal; not the unfiltered observer-wrench intrinsic normal.')
        return applied,info,d

    def validate(self,info,xy,acceleration,d):
        c=self.controller;p=c.plant;g=d['reference_generator'];a=d['allocation']
        for key,dkey in [('reference_qpos','used_reference_qpos'),('reference_qvel','used_reference_qvel'),
                         ('reference_quat','used_reference_quat'),('rolling_feedforward','used_rolling_feedforward'),
                         ('feedback_reference_qvel','used_feedback_reference_qvel'),('feedback_gain','native_gain'),('error','used_error')]:
            np.testing.assert_array_equal(info[key],d[dkey])
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        np.testing.assert_array_equal(d['used_reference_qpos'][:3],d['raw_native_reference_qpos'][:3])
        np.testing.assert_array_equal(d['used_reference_qpos'][7:],d['raw_native_reference_qpos'][7:])
        np.testing.assert_array_equal(d['used_reference_qvel'][:3],d['raw_native_reference_qvel'][:3])
        np.testing.assert_array_equal(info['estimate']['normal'],d['holding_normal'])
        loads=d['held_after']['loads'] if d['held_after'] is not None else d['measurement_loads_N']
        expected=c.params.support_feedforward*c.support_torque(d['holding_normal'],loads)
        np.testing.assert_array_equal(info['support_command'],expected);np.testing.assert_array_equal(d['holding_command'],expected)
        np.testing.assert_allclose(info['lqr_command'],-d['native_gain']@d['used_error'],atol=1e-12,rtol=0)
        ledger=sum(np.asarray(info[key]) for key in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta'])
        np.testing.assert_allclose(info['requested'],ledger,atol=1e-11,rtol=0)
        np.testing.assert_array_equal(d['actual_applied'],np.clip(info['requested'],-p.bounds,p.bounds))
        np.testing.assert_array_equal(c._vref,d['used_reference_qvel'])
        if d['touching']:
            np.testing.assert_array_equal(d['held_after']['vref'],d['used_reference_qvel'])
            np.testing.assert_array_equal(d['held_after']['feedforward'],d['used_rolling_feedforward'])
        elif d['held_before'] is not None:
            for key in ['vref','feedforward','gain']:
                np.testing.assert_array_equal(d['held_before'][key],d['held_after'][key])
        np.testing.assert_allclose(d['used_reference_qvel'][3:6],g['actual_body_rotation'].T@g['omega_world'],atol=1e-14,rtol=0)
        assert abs(g['omega_world']@g['desired_up_world'])<1e-12
        assert np.linalg.norm(g['theta_rad'])<=np.radians(self.settings['max_tilt_deg'])+1e-12
        assert np.linalg.norm(g['theta_dot_rad_s'])<=np.radians(self.settings['max_rate_deg_s'])+1e-12
        assert np.all(abs(a['drive'])<=a['bounds']+1e-10)
        if len(a['rows']):
            np.testing.assert_allclose(a['matrix']@a['drive']-a['rhs'],a['residual_xy'].reshape(-1),atol=1e-12,rtol=0)
        if self.variant=='C':assert g['map_pair'] is None and d['ideal_pair_queries_this_command']==0
        else:assert d['ideal_pair_queries_this_command']==1 and g['map_pair'] is not None
        return dict(passed=True,numerical_coordination_valid=d['coordination_numerical_valid'],scope='Declared reference-input algebra/used cache/current holding consumer checks; separate numerical coordination acceptance fails on any bounded-solver failure. Original native reference/output integrity is not claimed.')
