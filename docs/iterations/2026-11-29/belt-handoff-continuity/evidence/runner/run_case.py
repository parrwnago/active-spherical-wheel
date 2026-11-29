"""I108 opt-in post-native belt handoff experiment on the original I91 straight.

Native feedback inputs/components stay raw; explicit post-native belt deltas
produce truthful actual requested/applied inputs for plant, mirror and observer.
"""
from contextlib import ExitStack, nullcontext
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse
import hashlib
import importlib.util
import json
import shutil
import sys
import traceback
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
I91=ROOT/'results/baseline_trajectory_suite_20261128'
OLD=ROOT/'results/tangent_heading_routes_20261127'
HELPER=ROOT/'results/causal_replay_20261126/substep_trace.py'
I91_REGISTRATION=I91/'protocol/frozen_stage02/registration.json'
JOBS=[
    dict(job_id='straight_m100_N',case_id='straight_m100_N',variant='N',route='straight',physical_stop_s=45.,nominal_stop_s=45.,capture_s=[20.,24.]),
    dict(job_id='straight_m100_S',case_id='straight_m100_N',variant='S',route='straight',physical_stop_s=45.,nominal_stop_s=45.,capture_s=[20.,24.],native_job='straight_m100_N'),
]
SETTINGS=dict(iteration='I-108',stage='belt preparation to loaded feedback continuity',jobs=JOBS,
    control_dt_s=.005,physics_dt_s=.001,design_bounds=[1.5,.6,.6,.3,.3],
    operating_bounds=[1.5,.6,.6,.6,.6],
    policy='After control index4000 (20s), only final belt-B output uses raw kinematic preview matching with a120ms inferred-load blend and a3m/s^2 total speed slew; persist through45s terminal with no24s restoration. Native inputs/components and other four outputs unchanged.',
    no_default_change=True,descriptive_probe_no_adoption_gate=True,
    combination_tested=False,configuration_triggered_not_time_gated=False,
    enable_control_index=4000,enable_time_s=20.,no_restoration_before_terminal=True,
    alpha_transition_s=.12,belt_B_slew_m_s2=3.,policy_control_index=4)



def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);result=importlib.util.module_from_spec(spec)
    sys.modules[name]=result;spec.loader.exec_module(result);return result


i91=module(I91/'runner/run_case.py','_i108_i91_runner')
capacity=i91.capacity
safe=i91.safe
write=i91.write


def baseline_path(case):
    return I91/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz'


def job_for(job_id):
    choices=[x for x in JOBS if x['job_id']==job_id]
    if len(choices)!=1:raise ValueError('One frozen I108 job ID required')
    return choices[0]


def bind_physical(state,obj):
    """Permit repeat workspace access while rejecting a replacement plant."""
    previous=state.get('physical')
    if previous is not None and previous is not obj:raise AssertionError('Only one physical plant allowed')
    state['physical']=obj
    return previous is None


def preflight(protocol_path,job_id):
    protocol=json.loads(Path(protocol_path).read_text());job=job_for(job_id)
    if protocol.get('iteration')!='I-108' or protocol.get('runner_settings')!=SETTINGS:
        raise ValueError('Frozen I108 initial settings required')
    for group in ['source_sha256','input_sha256']:
        for name,expected in protocol[group].items():
            if sha(ROOT/name)!=expected:raise ValueError('Registered I108 source/input changed: '+name)
    i91.preflight(I91_REGISTRATION,job['case_id'])
    seal=json.loads((I91/'campaign/outputs_sealed.json').read_text())
    p=baseline_path(job['case_id']);entry=seal['files'][str(p.relative_to(I91))]
    if sha(p)!=entry['sha256'] or p.stat().st_size!=entry['bytes']:raise ValueError('Original I91 baseline changed')
    return protocol,job


def compare_native(new_path,job):
    fields=[]
    with np.load(baseline_path(job['case_id']),allow_pickle=False) as old,np.load(new_path,allow_pickle=False) as new:
        assert set(old.files)==set(new.files) and len(old.files)==79
        n=int(round(job['physical_stop_s']/.005))+1;assert len(new['time_s'])==n
        for key in old.files:
            expected=old[key][:n].copy()
            if key=='command_held_after_row':expected[-1]=False
            actual=new[key]
            fields.append(dict(field=key,bit_exact=actual.dtype==expected.dtype and actual.shape==expected.shape and actual.tobytes()==expected.tobytes(),
                               shortened_terminal_mask_exception=key=='command_held_after_row' and job['physical_stop_s']<job['nominal_stop_s']))
    return dict(iteration='I-108',job=job['job_id'],passed=all(x['bit_exact'] for x in fields),fields=fields,
        rows=n,physical_stop_s=job['physical_stop_s'],nominal_reference_stop_s=job['nominal_stop_s'])


def compare_candidate_prefix(native_path,candidate_path):
    """Prove all79 history before intervention and pre-actuation state at20s."""
    with np.load(native_path,allow_pickle=False) as native,np.load(candidate_path,allow_pickle=False) as candidate:
        assert set(native.files)==set(candidate.files) and len(native.files)==79
        count=int(np.count_nonzero(native['time_s']<SETTINGS['enable_time_s']-1e-8))
        assert count==SETTINGS['enable_control_index']
        assert len(candidate['time_s'])>count,'Candidate must reach the20s declared intervention'
        fields=[]
        for name in native.files:
            a=native[name][:count];b=candidate[name][:count]
            fields.append(dict(field=name,bit_exact=a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()))
        physical=['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_observer_interval_mean']
        boundary={name:np.asarray(native[name][count]).tobytes()==np.asarray(candidate[name][count]).tobytes() for name in physical}
        def changed(name):
            a=native[name][:len(candidate['time_s'])];b=candidate[name]
            aa=np.ascontiguousarray(a).view(np.uint8).reshape(len(a),-1)
            bb=np.ascontiguousarray(b).view(np.uint8).reshape(len(b),-1)
            rows=np.flatnonzero(np.any(aa!=bb,axis=1))
            return None if len(rows)==0 else float(candidate['time_s'][rows[0]])
        return dict(passed=all(x['bit_exact'] for x in fields) and all(boundary.values()),
            fields=fields,all79_prefix_rows=count,prefix_end_exclusive_s=SETTINGS['enable_time_s'],
            pre_actuation_at_enable_s=boundary,first_applied_change_s=changed('exact_applied'),
            first_qpos_change_s=changed('exact_qpos'),first_qvel_change_s=changed('exact_qvel'))


def require_native(path,job,protocol_path):
    if path is None:raise ValueError('Candidate needs its completed native comparator')
    p=Path(path);out=json.loads((p/'outcome.json').read_text())
    if not(out.get('job_id')==job['native_job'] and out.get('native_all79_exact') and out.get('integrity_passed')
           and out.get('physical_horizon_reached') and out.get('protocol_sha256')==sha(protocol_path)):
        raise ValueError('Completed exact native comparator from this protocol required')


def native_structure_error(controller,info):
    """Read-only independent reconstruction of native feedback's used error."""
    import mujoco
    plant=controller.plant;normal=np.asarray(info['estimate']['normal'])
    target=np.asarray(info['reference_qpos']).copy();quat=plant.data.qpos[3:7]
    yaw=float(np.arctan2(2*(quat[0]*quat[3]+quat[1]*quat[2]),1-2*(quat[2]**2+quat[3]**2)))
    mujoco.mju_mulQuat(target[3:7],np.asarray(info['reference_quat']),np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)]))
    target[2]=plant.data.qpos[2]
    used=np.asarray(info['feedback_reference_qvel']).copy()
    expected_z=-float(normal[:2]@used[:2])/max(normal[2],.2)
    if abs(used[2]-expected_z)>1e-12:raise AssertionError('Native vertical reference rule changed')
    error=plant.error(target,used)
    c,s=np.cos(yaw),np.sin(yaw);world_to_heading=np.array([[c,s],[-s,c]])
    error[:2]=world_to_heading@error[:2];error[9:11]=world_to_heading@error[9:11]
    error[6:9]=(error[6:9]+np.pi)%(2*np.pi)-np.pi;error[7:9]=0.
    if controller.params.shaft_error=='free':error[6]=0.
    elif controller.params.shaft_error=='rolling':error[6]=error[0]/controller.radius-error[4]
    if controller._yaw_error is not None and controller.params.heading_actuation=='lqr':error[5]=controller._yaw_error
    return error


def validate_candidate_boundary(controller,info,xy,acceleration,row):
    """Native input boundary plus independent explicit post-command ledger."""
    normal=np.asarray(info['estimate']['normal']);held=controller._held
    loads=dict(info['measurement']['loads_N']) if held is None else dict(held['loads'])
    expected=np.array(controller.ordinary['design']['K'] if held is None else held['gain'],copy=True)
    expected[0]=controller.ordinary['design']['K'][0]
    np.testing.assert_array_equal(info['feedback_gain'],expected)
    np.testing.assert_array_equal(info['reference_quat'],controller.reference_attitude(normal,acceleration))
    np.testing.assert_array_equal(info['support_command'],controller.params.support_feedforward*controller.support_torque(normal,loads))
    np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
    np.testing.assert_array_equal(info['reference_quat'],info['reference_qpos'][3:7])
    error=native_structure_error(controller,info)
    np.testing.assert_allclose(info['error'],error,rtol=0,atol=1e-11)
    np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@error,rtol=0,atol=1e-11)
    diag=row['feature'];row['_adapter'].validate(info,xy,acceleration,diag)
    native=sum(np.asarray(info[k]) for k in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta'])
    np.testing.assert_allclose(diag['native_requested'],native,rtol=0,atol=1e-11)
    np.testing.assert_array_equal(diag['native_applied'],np.clip(diag['native_requested'],-controller.plant.bounds,controller.plant.bounds))
    np.testing.assert_array_equal(diag['native_clipping'],np.asarray(diag['native_applied'])-diag['native_requested'])
    delta=np.asarray(diag['handoff_command_delta'])
    if delta.shape!=(5,) or np.any(delta[:4]):raise AssertionError('Only belt-B requested channel may change')
    np.testing.assert_allclose(info['requested'],native+delta,rtol=0,atol=1e-11)
    np.testing.assert_array_equal(diag['used_requested'],info['requested'])
    np.testing.assert_array_equal(diag['used_applied'],row['applied_command'])
    np.testing.assert_array_equal(diag['used_requested'][:4],np.asarray(diag['native_requested'])[:4])
    np.testing.assert_array_equal(diag['used_applied'][:4],np.asarray(diag['native_applied'])[:4])
    np.testing.assert_array_equal(diag['used_applied'],np.clip(info['requested'],-controller.plant.bounds,controller.plant.bounds))
    np.testing.assert_array_equal(info['clipping_command_delta'],np.asarray(diag['used_applied'])-info['requested'])
    row['candidate_declared_boundary_verified']=True
    row['feedback_error_reconstruction_max_abs']=float(np.max(abs(np.asarray(info['error'])-error)))


def instrumented_command(native_command,variant,feature_rows,counts):
    adapters={}
    def command(controller,xy,velocity,acceleration):
        import contextlib
        key=id(controller)
        if key not in adapters:
            if variant=='N':adapters[key]=(None,None)
            else:
                implementation=module(BASE/'feature/adapter.py','_i108_extra_adapter')
                adapters[key]=(implementation.FeatureAdapter(controller),implementation)
        adapter,implementation=adapters[key]
        calls=dict(estimator=0,observer=0,preview=0)
        original_estimator=controller.estimator.update;original_observer=controller.observer.update;original_preview=controller.synchronizer.preview
        normal_before=controller.estimator.normal.copy();estimator_record={}
        def estimator(measurement,dt,rim_axis=None,hold_axis=False):
            calls['estimator']+=1
            value=original_estimator(measurement,dt,rim_axis,hold_axis)
            estimator_record.update(normal_before=normal_before,normal_after=controller.estimator.normal.copy(),
                rim_axis=None if rim_axis is None else np.asarray(rim_axis).copy(),native_hold_axis=bool(hold_axis),passed_hold_axis=bool(hold_axis),
                raw_normal=None if value['raw_normal'] is None else np.asarray(value['raw_normal']).copy())
            return value
        def observer(*args,**kwargs):calls['observer']+=1;return original_observer(*args,**kwargs)
        def preview(*args,**kwargs):calls['preview']+=1;return original_preview(*args,**kwargs)
        context=adapter.command_context(np.asarray(velocity,float)) if adapter is not None else contextlib.nullcontext()
        with patch.object(controller.estimator,'update',estimator),patch.object(controller.observer,'update',observer),patch.object(controller.synchronizer,'preview',preview),context:
            applied,info=native_command(controller,xy,velocity,acceleration)
        if calls!=dict(estimator=1,observer=1,preview=1):raise AssertionError('Exactly one estimator/observer/preview required')
        if adapter is not None:
            applied,info,feature=adapter.finish(applied,info)
        else:
            feature=dict(enabled=False,active=False)
        row=dict(time_s=float(controller.plant.data.time),variant=variant,requested_velocity=np.asarray(velocity).copy(),
            feature=feature,estimator=estimator_record,requested_command=np.asarray(info['requested']).copy(),
            applied_command=np.asarray(applied).copy(),used_reference_qpos=np.asarray(info['reference_qpos']).copy(),
            used_reference_quat=np.asarray(info['reference_quat']).copy(),raw_allocation_drive_reference=np.asarray(info['allocation_drive_reference']).copy(),
            feedback_reference_qvel=np.asarray(info['feedback_reference_qvel']).copy(),
            raw_native_reference_quat=controller.reference_attitude(info['estimate']['normal'],acceleration).copy(),
            candidate_declared_boundary_verified=False,native_original_boundary_verified=False,_adapter=adapter,_module=implementation)
        feature_rows.append(row);controller._i108_last_feature_row=row
        for name,value in calls.items():counts[name]=counts.get(name,0)+value
        counts['commands']=counts.get('commands',0)+1
        return applied,info
    return command


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol',type=Path,required=True);parser.add_argument('--job',choices=[x['job_id'] for x in JOBS],required=True)
    parser.add_argument('--output',type=Path);parser.add_argument('--native',type=Path)
    parser.add_argument('--preflight-only',action='store_true');parser.add_argument('--run',action='store_true')
    args=parser.parse_args();protocol_path=args.protocol.resolve();protocol,job=preflight(protocol_path,args.job)
    if args.preflight_only:
        print(json.dumps(dict(passed=True,physics_run=False,job=job)));return
    if not args.run or args.output is None:raise ValueError('Explicit --run and new --output required')
    if job['variant']!='N':require_native(args.native,job,protocol_path)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    for name in protocol['source_sha256']:
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
    shutil.copy2(protocol_path,out/'protocol.json')
    write(out/'registered_before_physics.json',dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),job=job,
        protocol_sha256=sha(protocol_path),measurement_boundary='Exact simulated q/v and observer/geometry only; physical contacts diagnostic-only.',
        candidate_boundary='N original native checker. S unchanged native gain/support/XY/raw-attitude/error/LQR inputs plus explicit post-native belt-command delta; inherited native_feedback_boundary_verified verifies native inputs, not absence of output intervention.',
        no_default_change=True,native_output_policy_unchanged=job['variant']=='N'))
    child=out/'child'
    for folder,names in dict(adapter=['tangent_heading_adapter.py'],runtime=['route.py','heading_reference.py'],protocol=['protocol.json']).items():
        (child/folder).mkdir(parents=True)
        for name in names:shutil.copy2(OLD/folder/name,child/folder/name)
    parent=module(OLD/'campaign_tools/run_case.py','_i108_original_parent')
    recorder=module(HELPER,'_i108_immutable_trace');parent.BOUNDS=capacity.operating_bounds(.6)
    from spherical_wheel.offroad_control import OffroadController
    import spherical_wheel.gazebo.experiments as gx
    original_plant,original_mirror,original_run=gx.GazeboWorkspace.plant,gx.GazeboWorkspace.mirror,gx.run_gazebo
    original_command=OffroadController.command;original_boundary=parent.assert_native_feedback
    state={'configured':False};traces=[];rows=[];counts={};returned=False;capture=None
    with ExitStack() as stack:
        def physical(workspace,terrain):
            obj=original_plant(workspace,terrain);first=bind_physical(state,obj);state['workspace']=workspace
            if first:
                trace=recorder.SubstepTrace(obj,start_s=job['capture_s'][0],end_s=job['capture_s'][1])
                stack.enter_context(trace.instrument());traces.append(trace)
            return obj
        def mirror(workspace):
            obj=original_mirror(workspace)
            if not state['configured']:
                identity=parent.design_identity(workspace.design);config_sha=capacity.apply_operating_cap(workspace,state['physical'],obj,.6)
                if parent.design_identity(workspace.design)!=identity:raise AssertionError('Original numerical gains changed')
                state.update(mirror=obj,bank_identity=identity,config_sha=config_sha,configured=True)
                write(out/'capacity_before_controller.json',dict(iteration='I-108',job=job['job_id'],design_bounds=workspace.design.designer.bounds,
                    physical_bounds=state['physical'].bounds,mirror_bounds=obj.bounds,config_sha256=config_sha,bank_numeric_sha256=identity))
            elif obj is not state['mirror']:raise AssertionError('Mirror replaced')
            capacity.verify_operating_cap(workspace,state['physical'],obj,.6,state['config_sha']);return obj
        def run(workspace,terrain,path,params=None,**kwargs):
            if path.total_duration_s!=job['nominal_stop_s']:raise AssertionError('Original path clock changed')
            kwargs['duration_s']=job['physical_stop_s'];return original_run(workspace,terrain,path,params,**kwargs)
        def boundary(controller,info,xy,acceleration):
            row=controller._i108_last_feature_row
            original_boundary(controller,info,xy,acceleration)
            row['native_original_boundary_verified']=True
            if job['variant']!='N':validate_candidate_boundary(controller,info,xy,acceleration,row)
        try:
            with patch.object(gx.GazeboWorkspace,'plant',physical),patch.object(gx.GazeboWorkspace,'mirror',mirror),patch.object(gx,'run_gazebo',run),\
                    patch.object(OffroadController,'command',instrumented_command(original_command,job['variant'],rows,counts)),patch.object(parent,'assert_native_feedback',boundary):
                parent.run_case(child,job['case_id'])
            returned=True
        except BaseException:
            write(out/'runner_failure.json',dict(iteration='I-108',job=job,traceback=traceback.format_exc(),counts=counts));raise
        finally:
            if traces:capture=traces[0].save(out/'substeps.npz');write(out/'capture_receipt.json',capture)
            with (out/'feature_rows.jsonl').open('x') as f:
                for row in rows:f.write(json.dumps(safe({k:v for k,v in row.items() if not k.startswith('_')}),sort_keys=True,allow_nan=False)+'\n')
            write(out/'diagnostic_metadata.json',dict(iteration='I-108',job=job,original_returned=returned,counts=counts,native_output_policy_unchanged=job['variant']=='N',
                inherited_precision_flag_semantics='For N original native checker; S unchanged native feedback inputs with post-native handoff output. Native component fields remain raw; exact_requested/exact_applied are actual used input. Sidecar raw native input and handoff delta are authoritative.',
                original_child_metadata_qualification='I76 child metadata inherited; outer I108 defines .6 operating bounds and full45s straight route with10s goal hold. S is explicitly declared post-native belt handoff; no default promotion or general stability claim.'))
    inner=child/'campaign/runs'/job['case_id'];n=int(round(job['physical_stop_s']/.005))+1
    integrity=i91.inspect_precision(inner/'precision.npz',dict(expected_rows=n,duration_s=job['physical_stop_s']))
    actual_rows=integrity['rows']
    if counts!=dict(estimator=actual_rows,observer=actual_rows,preview=actual_rows,commands=actual_rows):raise AssertionError('Wrong command call counts')
    expected_substeps=int(round((job['capture_s'][1]-job['capture_s'][0])/.001))
    assert capture['metadata']['failed_holds']==0 and capture['substep_rows']==5*capture['metadata']['completed_holds']
    if integrity['physical_horizon_reached']:assert capture['substep_rows']==expected_substeps
    if job['variant']=='N':
        if not integrity['physical_horizon_reached']:raise AssertionError('Native comparator failed to reach its known complete horizon')
        parity=compare_native(inner/'precision.npz',job);write(out/'parity_receipt.json',parity)
        if not parity['passed']:raise AssertionError('Fresh native all79 mismatch')
        assert all(row['native_original_boundary_verified'] for row in rows)
    else:
        parity=None;assert all(row['candidate_declared_boundary_verified'] for row in rows)
        prefix=compare_candidate_prefix(args.native/'child/campaign/runs'/job['case_id']/'precision.npz',inner/'precision.npz')
        write(out/'prefix_receipt.json',prefix)
        if not prefix['passed']:raise AssertionError('Candidate all79 pre20s or physical/observer boundary mismatch')
    capacity.verify_operating_cap(state['workspace'],state['physical'],state['mirror'],.6,state['config_sha'])
    preflight(protocol_path,args.job)
    summary=json.loads((inner/'summary.json').read_text())
    write(out/'outcome.json',dict(iteration='I-108',job_id=job['job_id'],job=job,physical_horizon_reached=integrity['physical_horizon_reached'],
        actual_end_s=integrity['end_s'],precision_rows=actual_rows,native_all79_exact=parity['passed'] if parity else None,candidate_all79_prefix_exact=prefix['passed'] if job['variant']!='N' else None,
        integrity_passed=True,physical_failure=summary.get('failure'),protocol_sha256=sha(protocol_path),source_inputs_unchanged=True,
        full_route_complete=integrity['physical_horizon_reached'] and job['physical_stop_s']==job['nominal_stop_s'],acceptance_not_automatic=True,no_default_change=True,native_output_policy_unchanged=job['variant']=='N'))
    write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
    print(json.dumps(safe(dict(job=job['job_id'],recording_completed=True,physical_horizon_reached=integrity['physical_horizon_reached'],rows=actual_rows,native_all79_exact=parity['passed'] if parity else None))),flush=True)


if __name__=='__main__':main()
