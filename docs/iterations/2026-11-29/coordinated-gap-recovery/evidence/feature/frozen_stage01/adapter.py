"""I99 H: exact I95 G adapter plus two explicitly conditioned normal consumers.

The raw reference accessor is captured without changing its result. Only the
G composition call and the original feedback's support-torque consumer use the
new control normal. The normal argument to native feedback remains RAW, as do
the observer, vertical velocity rule, rolling records, gain schedule and preview.
"""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json,copy
import numpy as np

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m


g=module(ROOT/'results/gap_recovery_and_reference_20261128/gap/adapter.py','i99_exact_G_adapter')
nf=module(HERE/'normal_filter.py','i99_control_normal')


def support_formula(controller,normal,loads):
    """Pure copy of native static geometry for the raw diagnostic only."""
    data=controller.plant.data
    shaft=data.xmat[controller.plant.fork_id].reshape(3,3)[:,1]
    shell=data.xmat[controller.carrier_id].reshape(3,3)[:,0]
    lever=controller.weight*controller.radius;total=sum(loads.values());result=np.zeros(5)
    result[0]=lever*np.cross(shaft,normal)[2]
    if total>1e-6:
        torque=lever*np.cross(shell,normal)[2]
        result[1]=torque*loads['shell_A']/total;result[2]=torque*loads['shell_B']/total
    return result


class FeatureAdapter:
    def __init__(self,controller):
        self.controller=controller;self.G=g.FeatureAdapter(controller)
        self.settings=json.loads((HERE/'settings.json').read_text())
        self.filter=nf.ControlNormal(self.settings['control_normal_time_constant_s'],self.settings['control_dt_s'])
        self.pending=None

    def reset(self):
        self.G.recovery.reset();self.G.previous_requested=None;self.filter.reset();self.pending=None

    @contextmanager
    def command_context(self,velocity):
        c=self.controller;native_feedback=c._terrain_feedback;reference=c.reference_attitude
        support=c.support_torque;update=self.G.recovery.update;compose=g.apply_world_lean
        self.pending=None;token=dict(phase='await_reference',reference_calls=0,support_calls=0,feedback_calls=0)
        captured={};control={};composed={}
        def raw_reference(normal,acceleration):
            result=reference(normal,acceleration)
            if token['phase']=='await_reference':
                token['reference_calls']+=1
                captured.update(raw_normal=np.asarray(normal).copy(),acceleration=np.asarray(acceleration).copy(),raw_native_reference_quat=np.asarray(result).copy())
                token['phase']='reference_captured'
            return result
        def recovery_update(time_s,desired,actual,loads,axis,normal,up,angular,saturated=False):
            if token['phase']!='reference_captured':raise AssertionError('One raw target construction before G update')
            state=update(time_s,desired,actual,loads,axis,normal,up,angular,saturated)
            np.testing.assert_array_equal(normal,captured['raw_normal'])
            control.update(self.filter.update(normal,time_s,activate=state['mode']=='shift'))
            token['phase']='compose_G'
            return state
        def controlled_composition(native_quat,offset,cap):
            if token['phase']!='compose_G':raise AssertionError('Only original G composition is conditioned')
            np.testing.assert_array_equal(native_quat,captured['raw_native_reference_quat'])
            raw_G,raw_delivered,raw_scale=compose(native_quat,offset,cap)
            if not control['active'] or control['initialized_now']:
                base=np.array(native_quat,copy=True)
            else:base=reference(control['control_normal'],captured['acceleration'])
            used,delivered,scale=compose(base,offset,cap)
            composed.update(raw_native_reference_quat=np.asarray(native_quat).copy(),
                unconditioned_G_reference_quat=np.asarray(raw_G).copy(),
                unconditioned_G_delivered_offset_rad=np.asarray(raw_delivered).copy(),unconditioned_G_projection_scale=raw_scale,
                control_base_reference_quat=np.asarray(base).copy(),used_reference_quat=np.asarray(used).copy())
            token['phase']='native_feedback_ready'
            return used,delivered,scale
        def feedback(qref,vref,feedforward,normal,measurement,touching):
            if token['phase']!='native_feedback_ready' or token['feedback_calls']:raise AssertionError('One original feedback call after G composition')
            token['feedback_calls']+=1
            np.testing.assert_array_equal(normal,captured['raw_normal'])
            np.testing.assert_array_equal(qref[3:7],composed['used_reference_quat'])
            saved_vref=np.asarray(vref).copy();saved_ff=np.asarray(feedforward).copy();saved_normal=np.asarray(normal).copy()
            support_record={}
            def controlled_support(received_normal,loads):
                if token['support_calls']:raise AssertionError('One support consumer in original feedback')
                token['support_calls']+=1
                np.testing.assert_array_equal(received_normal,saved_normal)
                raw=support_formula(c,received_normal,loads)
                used=support(control['control_normal'],loads) if control['active'] and not control['initialized_now'] else support(received_normal,loads)
                support_record.update(raw_native_support_command=c.params.support_feedforward*raw,
                    used_support_command=c.params.support_feedforward*np.asarray(used),support_loads_N=dict(loads))
                return used
            # The scoped token cannot condition preview or diagnostic support calls.
            with patch.object(c,'support_torque',controlled_support):
                command,returned=native_feedback(qref,vref,feedforward,normal,measurement,touching)
            if token['support_calls']!=1:raise AssertionError('One support consumer required')
            np.testing.assert_array_equal(returned['support_torque'],support_record['used_support_command'])
            for value,saved in [(vref,saved_vref),(feedforward,saved_ff),(normal,saved_normal)]:np.testing.assert_array_equal(value,saved)
            self.pending=dict(composed,**support_record,normal_conditioner=copy.deepcopy(control),
                raw_normal=saved_normal,control_normal=np.asarray(control['control_normal']).copy(),
                captured_reference_acceleration=np.asarray(captured['acceleration']).copy(),
                native_vref=saved_vref,native_rolling_feedforward=saved_ff,
                used_gain=np.asarray(returned['K']).copy(),used_error=np.asarray(returned['error']).copy(),
                feedback_reference_qvel=np.asarray(returned['reference_qvel']).copy(),
                original_feedback_calls=1,original_support_consumer_calls=1,original_reference_construction_calls=token['reference_calls'],
                observer_or_preview_calls_added=0,vertical_reference_uses_raw_normal=True,
                preview_and_gain_normal_inputs_unchanged=True)
            token['phase']='feedback_complete'
            return command,returned
        with patch.object(c,'reference_attitude',raw_reference),patch.object(c,'_terrain_feedback',feedback),\
             patch.object(self.G.recovery,'update',recovery_update),patch.object(g,'apply_world_lean',controlled_composition):
            with self.G.command_context(velocity):yield
        if token['phase']!='feedback_complete':raise AssertionError('One complete scoped command required')

    def finish(self,info):
        if self.pending is None:raise AssertionError('One original feedback call required')
        result=dict(self.G.finish(info));result.update(copy.deepcopy(self.pending))
        result['reference_rotation']='Original G offset applied to conditioned control-base attitude; raw native and unconditioned G counterfactual targets are logged separately.'
        info['gap_recovery']=result
        return result

    def validate(self,info,xy,acceleration,d):
        c=self.controller;raw=np.asarray(d['raw_normal']);control=np.asarray(d['control_normal']);f=d['normal_conditioner']
        np.testing.assert_array_equal(raw,info['estimate']['normal'])
        np.testing.assert_array_equal(d['captured_reference_acceleration'],acceleration)
        expected_control=raw.copy() if not f['active'] or f['initialized_now'] else np.asarray(f['previous_control_normal'])+f['blend']*(raw-f['previous_control_normal'])
        if f['active'] and not f['initialized_now']:expected_control/=np.linalg.norm(expected_control)
        np.testing.assert_array_equal(control,expected_control)
        rawq=c.reference_attitude(raw,acceleration)
        np.testing.assert_array_equal(d['raw_native_reference_quat'],rawq)
        base=rawq.copy() if not f['active'] or f['initialized_now'] else c.reference_attitude(control,acceleration)
        np.testing.assert_array_equal(d['control_base_reference_quat'],base)
        cap=np.radians(self.G.recovery.settings.maximum_reference_tilt_deg)
        raw_G,raw_offset,raw_scale=g.apply_world_lean(rawq,d['offset_rad'],cap)
        used,delivered,scale=g.apply_world_lean(base,d['offset_rad'],cap)
        for actual,expected in [(d['unconditioned_G_reference_quat'],raw_G),(d['unconditioned_G_delivered_offset_rad'],raw_offset),
                                (info['reference_quat'],used),(info['reference_qpos'][3:7],used),(d['delivered_offset_rad'],delivered)]:np.testing.assert_array_equal(actual,expected)
        assert d['unconditioned_G_projection_scale']==raw_scale and d['geometric_projection_scale']==scale
        np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
        np.testing.assert_array_equal(info['reference_qvel'],d['native_vref'])
        np.testing.assert_array_equal(info['feedback_reference_qvel'],d['feedback_reference_qvel'])
        np.testing.assert_array_equal(info['feedback_gain'],d['used_gain']);np.testing.assert_array_equal(info['error'],d['used_error'])
        np.testing.assert_array_equal(info['rolling_feedforward'],d['native_rolling_feedforward'])
        np.testing.assert_array_equal(info['support_command'],d['used_support_command'])
        np.testing.assert_array_equal(d['raw_native_support_command'],c.params.support_feedforward*c.support_torque(raw,d['support_loads_N']))
        np.testing.assert_array_equal(d['used_support_command'],c.params.support_feedforward*c.support_torque(control,d['support_loads_N']))
        np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@info['error'],atol=1e-12,rtol=0)
        ledger=sum(np.asarray(info[key]) for key in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta'])
        np.testing.assert_allclose(info['requested'],ledger,atol=1e-12,rtol=0)
        assert d['estimator_normal_unchanged'] and d['rolling_feedforward_unchanged']
        return dict(passed=True,scope='Exact G state machine; only target quaternion and static support torque use separate conditioned normal. Native observer/hold, vertical vref, gains, rolling and preview remain raw.')
