"""I105 consistent feedback-private reaction-wheel reference on exact K.

Native controller source and measurements remain unchanged. Candidate feature
L reuses exact K and changes only declared feedback-private free-shell rates during Kgoal eligibility; native latch and raw caches retained.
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
JOBS=[dict(job_id='eight_p090_L',case_id='eight_p090_N',variant='L',route='eight',physical_stop_s=133.,nominal_stop_s=133.,capture_s=[122.,133.])]
HROOT=ROOT/'results/gap_coordinated_recovery_20261129'
KROOT=ROOT/'results/goal_heading_brake_20261129'
K_OUTER=KROOT/'campaign_stage02/eight_p090_K'
H_OUTER=HROOT/'campaign/eight_p090_H'
N_OUTER=HROOT/'campaign/eight_p090_N'
J_OUTER=ROOT/'results/goal_balance_release_20261129/campaign/eight_p090_J'
SETTINGS=dict(iteration='I-105',stage='consistent free-shell reaction reference in Kgoal mode',jobs=JOBS,
    control_dt_s=.005,physics_dt_s=.001,design_bounds=[1.5,.6,.6,.3,.3],operating_bounds=[1.5,.6,.6,.6,.6],
    no_default_change=True,configuration_triggered_not_time_gated=True,
    declared_change='Exact K+feedback-private free-shell rate reference mixed toward measured current rate by SAME Kgoal eligibility/ramp. Actual feedback error/-Ke truthful; outer raw refs/nominal/heldcache/bodybalance/bank/FF/observer/preview/KPD/caps unchanged. Effective feedback masking, no LQR stability proof.',
    baseline_reuse='One fresh L133 only; corrected sealed K plus H/N/J reused, all79 K-prefix proof and actual goal settling scored.')



def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);result=importlib.util.module_from_spec(spec)
    sys.modules[name]=result;spec.loader.exec_module(result);return result


def load_declared_parent(name):
    parent=module(HERE/'declared_parent.py',name)
    # The result-owned fork retains canonical I76 registration dependencies;
    # per-run runtime/protocol copies are still passed separately to run_case.
    parent.BASE=OLD
    return parent


i91=module(I91/'runner/run_case.py','_i105_i91_runner')
capacity=i91.capacity
safe=i91.safe
write=i91.write


def baseline_path(case):
    return I91/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz'


def job_for(job_id):
    choices=[x for x in JOBS if x['job_id']==job_id]
    if len(choices)!=1:raise ValueError('One frozen I105 job ID required')
    return choices[0]


def bind_physical(state,obj):
    """Permit repeat workspace access while rejecting a replacement plant."""
    previous=state.get('physical')
    if previous is not None and previous is not obj:raise AssertionError('Only one physical plant allowed')
    state['physical']=obj
    return previous is None


def preflight(protocol_path,job_id):
    protocol=json.loads(Path(protocol_path).read_text());job=job_for(job_id)
    if protocol.get('iteration')!='I-105' or protocol.get('runner_settings')!=SETTINGS:
        raise ValueError('Frozen I105 initial settings required')
    for group in ['source_sha256','input_sha256']:
        for name,expected in protocol[group].items():
            if sha(ROOT/name)!=expected:raise ValueError('Registered I105 source/input changed: '+name)
    i91.preflight(I91_REGISTRATION,job['case_id'])
    declared=load_declared_parent('_i105_declared_parent_preflight')
    declared.preflight(OLD,job['case_id'])
    seal=json.loads((I91/'campaign/outputs_sealed.json').read_text())
    p=baseline_path(job['case_id']);entry=seal['files'][str(p.relative_to(I91))]
    if sha(p)!=entry['sha256'] or p.stat().st_size!=entry['bytes']:raise ValueError('Original I91 baseline changed')
    return protocol,job


def compare_native(new_path,job,expected_path=None):
    fields=[]
    with np.load(baseline_path(job['case_id']) if expected_path is None else expected_path,allow_pickle=False) as old,np.load(new_path,allow_pickle=False) as new:
        assert set(old.files)==set(new.files) and len(old.files)==79
        n=int(round(job['physical_stop_s']/.005))+1;assert len(new['time_s'])==n
        for key in old.files:
            expected=old[key][:n].copy()
            if key=='command_held_after_row':expected[-1]=False
            actual=new[key]
            fields.append(dict(field=key,bit_exact=actual.dtype==expected.dtype and actual.shape==expected.shape and actual.tobytes()==expected.tobytes(),
                               shortened_terminal_mask_exception=key=='command_held_after_row' and job['physical_stop_s']<job['nominal_stop_s']))
    return dict(iteration='I-105',job=job['job_id'],passed=all(x['bit_exact'] for x in fields),fields=fields,
        rows=n,physical_stop_s=job['physical_stop_s'],nominal_reference_stop_s=job['nominal_stop_s'])


def require_baseline():
    for outer in [K_OUTER,H_OUTER,N_OUTER]:
        outcome=json.loads((outer/'outcome.json').read_text())
        if not(outcome['integrity_passed'] and outcome['physical_horizon_reached'] and outcome['precision_rows']==26601 and outcome['physical_failure'] is None):raise ValueError('Completed sealed I99 comparators required')
    if not json.loads((N_OUTER/'outcome.json').read_text())['native_all79_exact']:raise ValueError('I99 native proof missing')
    prior=json.loads((K_OUTER/'outcome.json').read_text())
    if not(prior['H_prefix_parity_passed'] and prior['declared_goal_heading_scope_verified']):raise ValueError('Corrected K declared-policy proof missing')


def first_row_difference(a,b):
    n=min(len(a),len(b));aa=np.ascontiguousarray(a[:n]).view(np.uint8).reshape(n,-1);bb=np.ascontiguousarray(b[:n]).view(np.uint8).reshape(n,-1)
    ids=np.flatnonzero(np.any(aa!=bb,axis=1));return int(ids[0]) if len(ids) else None


def inspect_goal_precision(path,job,rows):
    """Original native data/bounds guards with explicit declared-heading scope."""
    p=i91.arrays(path);n=len(p['time_s'])
    if len(p)!=79 or n<1 or n>job['expected_rows']:raise AssertionError('Wrong79field/horizon export')
    for name in ['exact_qpos','exact_qvel','exact_applied','exact_requested','exact_previous_applied','exact_input_bounds','exact_heading_command']:
        if len(p[name])!=n or not np.isfinite(p[name]).all():raise AssertionError('Invalid precision '+name)
    cap=capacity.operating_bounds(.6)
    np.testing.assert_array_equal(p['exact_input_bounds'],np.tile(cap,(n,1)))
    np.testing.assert_array_equal(p['exact_applied'],np.clip(p['exact_requested'],-cap,cap))
    np.testing.assert_array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
    assert p['no_truth_or_terrain_read_during_command'].all() and p['native_feedback_boundary_verified'].all()
    assert np.all(p['native_observer_update_count']==1) and len(rows)==n
    np.testing.assert_allclose(p['time_s'],np.arange(n)*.005,atol=1e-8,rtol=0)
    active=np.any(p['exact_heading_command']!=0,axis=1)
    for index in np.flatnonzero(active):
        if not rows[index]['declared_goal_heading_allowed'] or p['time_s'][index]<123.25-1e-8:raise AssertionError('Heading command outside declared goal scope')
    assert all(row['candidate_declared_boundary_verified'] for row in rows)
    return dict(rows=n,end_s=float(p['time_s'][-1]),physical_horizon_reached=n==job['expected_rows'] and abs(p['time_s'][-1]-job['duration_s'])<=1e-8,
        native_free_heading=bool(not active.any()),declared_goal_heading_scope_verified=True,qualification='Native zero-heading guard is explicitly replaced by verified goal-policy scope; real heading ledger retained, all other native data/bounds/observer guards unchanged.')


def compare_K_prefix(path):
    physical=['exact_qpos','exact_qvel','exact_previous_applied','exact_nominal_joints_before','exact_observer_wrench','exact_observer_generalized','exact_observer_interval_mean','truth_patch_loads_N','truth_patch_points_m','truth_equivalent_point_m']
    with np.load(K_OUTER/'child/campaign/runs/eight_p090_N/precision.npz',allow_pickle=False) as old,np.load(path,allow_pickle=False) as new:
        assert set(old.files)==set(new.files) and len(old.files)==79
        differences={k:first_row_difference(old[k],new[k]) for k in old.files};changed=[i for i in differences.values() if i is not None];first=min(changed) if changed else None
        if first is not None and new['time_s'][first]<123.25-1e-8:raise AssertionError('L changed a field before declared stop dwell')
        first_feedback=differences['exact_feedback_reference_qvel']
        if first!=first_feedback:raise AssertionError('A field changed before the first feedback-private rate-reference effect')
        stop=len(new['time_s']) if first is None else first
        for k in old.files:assert old[k][:stop].dtype==new[k][:stop].dtype and old[k][:stop].shape==new[k][:stop].shape and old[k][:stop].tobytes()==new[k][:stop].tobytes()
        first_applied=differences['exact_applied']
        if first_applied is not None:
            for k in physical:assert old[k][:first_applied+1].tobytes()==new[k][:first_applied+1].tobytes(),k
        return dict(all79_before_first_changed_field_exact=True,all79_K_before_first_private_feedback_effect_exact=True,first_private_feedback_effect_s=None if first_feedback is None else float(new['time_s'][first_feedback]),first_any_field_s=None if first is None else float(new['time_s'][first]),first_difference_s={k:None if i is None else float(new['time_s'][i]) for k,i in differences.items()},physical_observer_previous_input_through_first_applied_state_exact=True,qualification='A row records state before its new command acts; reference/requested/applied fields may differ at that row. Both K/L have122–1331ms captures; later states diverge after the intervention, so force differences are not same-state physical counterfactual causes.')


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
    """Allow declared feature targets, retaining strict native structure checks."""
    normal=np.asarray(info['estimate']['normal']);held=controller._held
    loads=dict(info['measurement']['loads_N']) if held is None else dict(held['loads'])
    expected=np.array(controller.ordinary['design']['K'] if held is None else held['gain'],copy=True)
    expected[0]=controller.ordinary['design']['K'][0]
    np.testing.assert_array_equal(info['feedback_gain'],expected)
    # Actual support uses the declared H/J control normal; adapter reconstructs it.
    np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
    np.testing.assert_array_equal(info['reference_quat'],info['reference_qpos'][3:7])
    error=native_structure_error(controller,info)
    np.testing.assert_allclose(info['error'],error,rtol=0,atol=1e-11)
    np.testing.assert_allclose(info['lqr_command'],-np.asarray(info['feedback_gain'])@error,rtol=0,atol=1e-11)
    # The feature-specific check reconstructs its exact allowed reference map.
    if hasattr(row['_adapter'],'validate'):
        row['_adapter'].validate(info,xy,acceleration,row['feature'])
    else:
        row['_module'].validate(controller,info,xy,acceleration,row['feature'])
    # Goal brake policy and its planned inputs are validated by the feature-specific guard.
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
                implementation=module(BASE/'feature/adapter.py','_i105_goal_adapter')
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
        feature=adapter.finish(info) if adapter is not None else dict(enabled=False,active=False)
        row=dict(time_s=float(controller.plant.data.time),variant=variant,requested_velocity=np.asarray(velocity).copy(),
            feature=feature,estimator=estimator_record,requested_command=np.asarray(info['requested']).copy(),
            applied_command=np.asarray(applied).copy(),declared_goal_heading_allowed=bool(info.get('declared_goal_heading_allowed',False)),used_reference_qpos=np.asarray(info['reference_qpos']).copy(),
            used_reference_quat=np.asarray(info['reference_quat']).copy(),raw_allocation_drive_reference=np.asarray(info['allocation_drive_reference']).copy(),
            feedback_reference_qvel=np.asarray(info['feedback_reference_qvel']).copy(),
            raw_native_reference_quat=controller.reference_attitude(info['estimate']['normal'],acceleration).copy(),
            candidate_declared_boundary_verified=False,native_original_boundary_verified=False,_adapter=adapter,_module=implementation)
        feature_rows.append(row);controller._i105_last_feature_row=row
        for name,value in calls.items():counts[name]=counts.get(name,0)+value
        counts['commands']=counts.get('commands',0)+1
        return applied,info
    return command


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol',type=Path,required=True);parser.add_argument('--job',choices=[x['job_id'] for x in JOBS],required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--preflight-only',action='store_true');parser.add_argument('--run',action='store_true')
    args=parser.parse_args();protocol_path=args.protocol.resolve();protocol,job=preflight(protocol_path,args.job)
    if args.preflight_only:
        print(json.dumps(dict(passed=True,physics_run=False,job=job)));return
    if not args.run or args.output is None:raise ValueError('Explicit --run and new --output required')
    require_baseline()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    for name in protocol['source_sha256']:
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
    shutil.copy2(protocol_path,out/'protocol.json')
    write(out/'registered_before_physics.json',dict(iteration='I-105',utc=datetime.now(timezone.utc).isoformat(),job=job,
        protocol_sha256=sha(protocol_path),measurement_boundary='Exact simulated q/v and observer/geometry only; physical contacts diagnostic-only.',
        candidate_boundary='L exact K plus declared feedback-private free-shell rate masking during same Kgoal mode. Actual used feedback refs/error/-Ke and heading stage retained, raw outer/cache refs preserved.',
        no_default_change=True))
    child=out/'child'
    for folder,names in dict(adapter=['tangent_heading_adapter.py'],runtime=['route.py','heading_reference.py'],protocol=['protocol.json']).items():
        (child/folder).mkdir(parents=True)
        for name in names:shutil.copy2(OLD/folder/name,child/folder/name)
    parent=load_declared_parent('_i105_declared_goal_parent')
    heading_geometry=module(OLD/'adapter/tangent_heading_adapter.py','_i105_original_heading_geometry')
    recorder=module(HELPER,'_i105_immutable_trace');parent.BOUNDS=capacity.operating_bounds(.6)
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
                write(out/'capacity_before_controller.json',dict(iteration='I-105',job=job['job_id'],design_bounds=workspace.design.designer.bounds,
                    physical_bounds=state['physical'].bounds,mirror_bounds=obj.bounds,config_sha256=config_sha,bank_numeric_sha256=identity))
            elif obj is not state['mirror']:raise AssertionError('Mirror replaced')
            capacity.verify_operating_cap(workspace,state['physical'],obj,.6,state['config_sha']);return obj
        def run(workspace,terrain,path,params=None,**kwargs):
            if path.total_duration_s!=job['nominal_stop_s']:raise AssertionError('Original path clock changed')
            kwargs['duration_s']=job['physical_stop_s'];return original_run(workspace,terrain,path,params,**kwargs)
        def boundary(controller,info,xy,acceleration):
            row=controller._i105_last_feature_row
            if job['variant']=='N':original_boundary(controller,info,xy,acceleration);row['native_original_boundary_verified']=True
            else:validate_candidate_boundary(controller,info,xy,acceleration,row)
        def allow_goal_heading(controller,info,xy,acceleration):
            row=controller._i105_last_feature_row
            if not info.get('declared_goal_heading_allowed',False) or row['time_s']<123.25-1e-8:return False
            validate_candidate_boundary(controller,info,xy,acceleration,row)
            return bool(row['candidate_declared_boundary_verified'])
        def declared_heading_diagnostics(adapter,info):
            c=adapter.controller;feature=c._i105_last_feature_row['feature'];brake=feature['goal_brake']
            if brake['ramp']<=0:return adapter.diagnostics(info)
            if float(c.heading_reference)!=adapter.initial_heading:raise AssertionError('Native initial heading latch mutated')
            # Reuse geometry/world-rate diagnostics only. No actual info or
            # command is zeroed; goal-specific target/PD/output overwrite the
            # disabled native helper's diagnostic template below.
            _,_,d=heading_geometry.helper_solution(c,float(info['yaw_rad']),brake['target_heading_rad'],0.,False)
            indices=brake['free_shell_indices']
            d.update(actual_helper_target_rad=float(brake['target_heading_rad']),actual_helper_rate_reference_rad_s=0.,
                helper_target_error_rad=float(brake['error_rad']),error_used_rad=float(brake['error_used_rad']),
                actual_helper_rate_measurement_rad_s=float(brake['world_z_rate_rad_s']),rate_error_rad_s=float(brake['world_z_rate_rad_s']),
                free_shell_mask=np.array([1 in indices,2 in indices],bool),eligible=bool(brake['eligible']),
                effective_motor_limit_Nm=float(brake['total_torque_limit_Nm']),wanted_world_yaw_torque_Nm=float(brake['wanted_yaw_reaction_Nm']),
                expected_command=np.asarray(info['heading_command']).copy())
            for key in heading_geometry.REFERENCE_KEYS:d[key]=float(adapter._sample[key])
            d.update(command_error_rad=heading_geometry.wrap(float(info['yaw_rad'])-adapter._sample['command_heading_rad']),raw_error_rad=heading_geometry.wrap(float(info['yaw_rad'])-adapter._sample['raw_heading_rad']),initial_heading_latched_rad=adapter.initial_heading,command_matches_registered_helper=True,tangent_policy_enabled=False,rate_limited=bool(adapter._sample.get('rate_limited',False)),acceleration_limited=bool(adapter._sample.get('acceleration_limited',False)))
            np.testing.assert_allclose(info['heading_command'],feature['used_heading_command'],atol=1e-12,rtol=0)
            np.testing.assert_allclose(info['heading_error_rad'],feature['actual_heading_error_rad'],atol=1e-12,rtol=0)
            return {key:np.asarray(value).copy() for key,value in d.items()}
        stack.enter_context(patch.object(parent,'declared_goal_heading_allowed',allow_goal_heading))
        stack.enter_context(patch.object(parent,'declared_goal_heading_diagnostics',declared_heading_diagnostics))
        try:
            with patch.object(gx.GazeboWorkspace,'plant',physical),patch.object(gx.GazeboWorkspace,'mirror',mirror),patch.object(gx,'run_gazebo',run),\
                    patch.object(OffroadController,'command',instrumented_command(original_command,job['variant'],rows,counts)),patch.object(parent,'assert_native_feedback',boundary):
                parent.run_case(child,job['case_id'])
            returned=True
        except BaseException:
            write(out/'runner_failure.json',dict(iteration='I-105',job=job,traceback=traceback.format_exc(),counts=counts));raise
        finally:
            if traces:capture=traces[0].save(out/'substeps.npz');write(out/'capture_receipt.json',capture)
            with (out/'feature_rows.jsonl').open('x') as f:
                for row in rows:f.write(json.dumps(safe({k:v for k,v in row.items() if not k.startswith('_')}),sort_keys=True,allow_nan=False)+'\n')
            write(out/'diagnostic_metadata.json',dict(iteration='I-105',job=job,original_returned=returned,counts=counts,
                inherited_precision_flag_semantics='L declared Kgoal heading and feedback-private reaction consistency; nativefreeheading=false truthfully retained. Sidecar candidate_declared_boundary_verified is authoritative.',
                original_child_metadata_qualification='I76 child metadata inherited; outer I105 defines actual .6 operating bounds,L133s; reused correctedK/H/N/J; actual private-feedback and heading ledgers, native-only policy incompatibilities reported.'))
    inner=child/'campaign/runs'/job['case_id'];n=int(round(job['physical_stop_s']/.005))+1
    integrity=inspect_goal_precision(inner/'precision.npz',dict(expected_rows=n,duration_s=job['physical_stop_s']),rows)
    actual_rows=integrity['rows']
    if counts!=dict(estimator=actual_rows,observer=actual_rows,preview=actual_rows,commands=actual_rows):raise AssertionError('Wrong command call counts')
    expected_substeps=int(round((job['capture_s'][1]-job['capture_s'][0])/.001))
    assert capture['metadata']['failed_holds']==0 and capture['substep_rows']==5*capture['metadata']['completed_holds']
    if integrity['physical_horizon_reached']:assert capture['substep_rows']==expected_substeps
    assert all(row['candidate_declared_boundary_verified'] for row in rows)
    parity=compare_K_prefix(inner/'precision.npz');write(out/'K_prefix_parity_receipt.json',parity)
    capacity.verify_operating_cap(state['workspace'],state['physical'],state['mirror'],.6,state['config_sha'])
    preflight(protocol_path,args.job)
    summary=json.loads((inner/'summary.json').read_text())
    write(out/'outcome.json',dict(iteration='I-105',job_id=job['job_id'],job=job,physical_horizon_reached=integrity['physical_horizon_reached'],
        actual_end_s=integrity['end_s'],precision_rows=actual_rows,native_all79_exact=None,reused_I99_H_N_comparators=True,
        integrity_passed=True,K_prefix_parity_passed=True,declared_reaction_consistency_scope_verified=True,declared_goal_heading_scope_verified=True,native_free_heading=integrity['native_free_heading'],physical_failure=summary.get('failure'),protocol_sha256=sha(protocol_path),source_inputs_unchanged=True,
        full_route_complete=integrity['physical_horizon_reached'] and job['physical_stop_s']==job['nominal_stop_s'],acceptance_not_automatic=True,no_default_change=True))
    write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
    print(json.dumps(safe(dict(job=job['job_id'],recording_completed=True,physical_horizon_reached=integrity['physical_horizon_reached'],rows=actual_rows,reused_I99_H_N_comparators=True))),flush=True)


if __name__=='__main__':main()
