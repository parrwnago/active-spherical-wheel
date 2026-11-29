"""I94 single-rule causal probe of rim-normal hold during requested motion.

Results-owned harness only. The original 133 s path is physically truncated at
45 s; no reference retiming. Native first must match all79 I91 prefix fields.
"""
from contextlib import ExitStack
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

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
I91 = ROOT/'results/baseline_trajectory_suite_20261128'
OLD = ROOT/'results/tangent_heading_routes_20261127'
HELPER = ROOT/'results/causal_replay_20261126/substep_trace.py'
I91_REGISTRATION = I91/'protocol/frozen_stage02/registration.json'
CASE = 'eight_p090_N'
BASELINE = I91/'campaign/runs'/CASE/'child/campaign/runs'/CASE/'precision.npz'
SETTINGS = dict(iteration='I-94',case_id=CASE,phase_rad=.9,yaw_deg=158.,
    physical_stop_s=45.,nominal_route_stop_s=133.,control_dt_s=.005,
    physics_dt_s=.001,expected_precision_rows=9001,design_belt_cap_m_s=.3,
    operating_belt_cap_m_s=.6,capture_window_s=[27.5,40.],
    expected_substeps=12500,expected_holds=2500,
    intervention_window_s=[25.,40.],intervention_hold_indices=[5000,8000],
    requested_speed_threshold_m_s=.01,rim_filter_time_constant_s=.2,
    variants=['native','release'],no_production_or_default_change=True)


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
    return h.hexdigest()


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec);sys.modules[name]=result
    spec.loader.exec_module(result);return result


i91=module(I91/'runner/run_case.py','_i94_immutable_i91')
capacity=i91.capacity
safe=i91.safe
write=i91.write


def suppress(variant,time_s,requested_velocity,native_hold_axis):
    if variant not in SETTINGS['variants']:raise ValueError('Unknown I94 arm')
    index=int(round(float(time_s)/SETTINGS['control_dt_s']))
    low,high=SETTINGS['intervention_hold_indices']
    return bool(variant=='release' and native_hold_axis and low<=index<high
                and np.linalg.norm(requested_velocity) > SETTINGS['requested_speed_threshold_m_s'])


def preflight(protocol_path):
    protocol=json.loads(Path(protocol_path).read_text())
    if protocol.get('iteration')!='I-94' or protocol.get('runner_settings')!=SETTINGS:
        raise ValueError('Frozen I94 runner settings required')
    for group in ['source_sha256','input_sha256']:
        for name,expected in protocol[group].items():
            if sha(ROOT/name)!=expected:raise ValueError('Registered I94 source/input changed: '+name)
    i91.preflight(I91_REGISTRATION,CASE)
    for p in [Path(__file__).resolve(),HERE/'settings.json',HELPER,I91/'runner/run_case.py']:
        key=str(p.relative_to(ROOT))
        if protocol['source_sha256'].get(key,protocol['input_sha256'].get(key))!=sha(p):
            raise ValueError('Missing canonical dependency: '+key)
    seal=json.loads((I91/'campaign/outputs_sealed.json').read_text())
    expected=seal['files'][str(BASELINE.relative_to(I91))]
    if sha(BASELINE)!=expected['sha256'] or BASELINE.stat().st_size!=expected['bytes']:
        raise ValueError('Original I91 case changed')
    return protocol


def compare_native(path):
    fields=[]
    with np.load(BASELINE,allow_pickle=False) as old,np.load(path,allow_pickle=False) as new:
        assert set(old.files)==set(new.files) and len(old.files)==79
        n=len(new['time_s']);assert n==SETTINGS['expected_precision_rows']
        for key in old.files:
            expected=old[key][:n].copy()
            if key=='command_held_after_row':expected[-1]=False
            actual=new[key]
            exact=actual.dtype==expected.dtype and actual.shape==expected.shape and actual.tobytes()==expected.tobytes()
            fields.append(dict(field=key,bit_exact=exact,shortened_terminal_mask_exception=key=='command_held_after_row'))
    return dict(iteration='I-94',passed=all(x['bit_exact'] for x in fields),fields=fields,
        prefix_rows=n,actual_end_s=45.,original_reference_end_s=133.,
        scope='Original all79 I91 fields through45s; terminal command-held mask explicitly shortened. No133s completion/goal claim.')


def require_native(path,protocol_path):
    if path is None:raise ValueError('Release arm requires its completed exact native comparator')
    out=json.loads((Path(path)/'outcome.json').read_text())
    if not(out.get('variant')=='native' and out.get('native_all79_prefix_exact')
           and out.get('integrity_passed') and out.get('physical_horizon_reached')
           and out.get('protocol_sha256')==sha(protocol_path)):
        raise ValueError('Completed I94 exact native comparator from same frozen protocol required')


def instrumented_command(native_command,variant,rows,counts):
    def command(controller,xy,velocity,acceleration):
        before=controller.estimator.normal.copy()
        update=controller.estimator.update
        observer_update=controller.observer.update
        preview=controller.synchronizer.preview
        time_s=float(controller.plant.data.time)
        requested_velocity=np.asarray(velocity,float).copy()
        if controller.params.rim_time_constant_s!=.2 or not controller.params.rim_aware:
            raise AssertionError('Original rim-aware .2s filter required')
        calls=dict(estimator=0,observer=0,preview=0);entry={}
        def observed(*args,**kwargs):
            calls['observer']+=1;return observer_update(*args,**kwargs)
        def previewed(*args,**kwargs):
            calls['preview']+=1;return preview(*args,**kwargs)
        def estimated(measurement,dt,rim_axis=None,hold_axis=False):
            calls['estimator']+=1
            active=suppress(variant,time_s,requested_velocity,hold_axis)
            passed=bool(hold_axis and not active)
            result=update(measurement,dt,rim_axis,passed)
            axis=None if rim_axis is None else np.asarray(rim_axis,float).copy()
            raw=None if result['raw_normal'] is None else np.asarray(result['raw_normal'],float).copy()
            after=controller.estimator.normal.copy()
            entry.update(time_s=time_s,native_hold_axis=bool(hold_axis),passed_hold_axis=passed,
                requested_velocity=requested_velocity,normal_before=before,normal_after=after,
                raw_normal=raw,rim_axis=axis,intervention_active=active,
                axial_before=None if axis is None else float(axis@before),
                axial_after=None if axis is None else float(axis@after),
                axial_raw=None if axis is None or raw is None else float(axis@raw))
            return result
        with patch.object(controller.estimator,'update',estimated),\
                patch.object(controller.observer,'update',observed),\
                patch.object(controller.synchronizer,'preview',previewed):
            applied,info=native_command(controller,xy,velocity,acceleration)
        if calls!=dict(estimator=1,observer=1,preview=1):
            raise AssertionError('Exactly one estimator, observer and preview call required')
        entry.update(inferred_loads_N=np.asarray(info['estimated_support_loads_N']).copy(),
            estimated_point_m=np.asarray(info['estimated_contact_point_m']).copy(),
            requested_command=np.asarray(info['requested']).copy(),applied_command=np.asarray(applied).copy())
        rows.append(entry)
        for name,value in calls.items():counts[name]=counts.get(name,0)+value
        counts['commands']=counts.get('commands',0)+1
        return applied,info
    return command


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol',type=Path,required=True)
    parser.add_argument('--variant',choices=SETTINGS['variants'],required=True)
    parser.add_argument('--output',type=Path);parser.add_argument('--native',type=Path)
    parser.add_argument('--preflight-only',action='store_true');parser.add_argument('--run',action='store_true')
    args=parser.parse_args();protocol_path=args.protocol.resolve();protocol=preflight(protocol_path)
    if args.preflight_only:
        print(json.dumps(dict(iteration='I-94',passed=True,physics_run=False,settings=SETTINGS,variant=args.variant)));return
    if not args.run or args.output is None:raise ValueError('Explicit --run and NEW --output required')
    if args.variant=='release':require_native(args.native,protocol_path)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    for name in protocol['source_sha256']:
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
    shutil.copy2(protocol_path,out/'protocol.json')
    write(out/'registered_before_physics.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),
        protocol_sha256=sha(protocol_path),variant=args.variant,settings=SETTINGS,
        intervention='Only suppress ContactEstimator.update hold_axis when release arm, original hold requested, control-index5000–7999 and requestedXYspeed>.01m/s. No new references/torques or signaloracle.',
        measurement_boundary='Same exact simulated q/v plus momentum observer and known geometry. Physical contacts evaluation-only.',
        shortened_route='Original133s path retained unchanged, physicalstop45s. No goal hold or full-route acceptance claim.',
        no_default_change=True))
    child=out/'child'
    for folder,names in dict(adapter=['tangent_heading_adapter.py'],runtime=['route.py','heading_reference.py'],protocol=['protocol.json']).items():
        (child/folder).mkdir(parents=True)
        for name in names:shutil.copy2(OLD/folder/name,child/folder/name)
    parent=module(OLD/'campaign_tools/run_case.py','_i94_original_native_parent')
    recorder=module(HELPER,'_i94_immutable_substep_helper')
    parent.BOUNDS=capacity.operating_bounds(.6)
    from spherical_wheel.offroad_control import OffroadController
    import spherical_wheel.gazebo.experiments as gx
    old_plant,old_mirror,old_run=gx.GazeboWorkspace.plant,gx.GazeboWorkspace.mirror,gx.run_gazebo
    old_command=OffroadController.command
    state={'configured':False};traces=[];rows=[];counts={};returned=False;capture=None
    with ExitStack() as stack:
        def plant(workspace,terrain):
            obj=old_plant(workspace,terrain)
            if 'physical' in state and state['physical'] is not obj:raise AssertionError('One physical plant required')
            state.update(workspace=workspace,physical=obj)
            if not traces:
                trace=recorder.SubstepTrace(obj,start_s=27.5,end_s=40.)
                stack.enter_context(trace.instrument());traces.append(trace)
            return obj
        def mirror(workspace):
            obj=old_mirror(workspace)
            if not state['configured']:
                identity=parent.design_identity(workspace.design)
                config_sha=capacity.apply_operating_cap(workspace,state['physical'],obj,.6)
                if parent.design_identity(workspace.design)!=identity:raise AssertionError('Numerical gains changed')
                state.update(mirror=obj,config_sha=config_sha,bank_identity=identity,configured=True)
                write(out/'capacity_before_controller.json',dict(iteration='I-94',variant=args.variant,
                    design_bounds=workspace.design.designer.bounds,physical_bounds=state['physical'].bounds,
                    mirror_bounds=obj.bounds,config_sha256=config_sha,bank_numeric_sha256=identity,
                    applied_after_design_before_live_controller=True))
            elif obj is not state['mirror']:raise AssertionError('Mirror replacement')
            capacity.verify_operating_cap(workspace,state['physical'],obj,.6,state['config_sha']);return obj
        def run(workspace,terrain,path,params=None,**kwargs):
            if path.total_duration_s!=133.:raise AssertionError('Original133s reference required')
            kwargs['duration_s']=45.
            return old_run(workspace,terrain,path,params,**kwargs)
        try:
            with patch.object(gx.GazeboWorkspace,'plant',plant),patch.object(gx.GazeboWorkspace,'mirror',mirror),\
                    patch.object(gx,'run_gazebo',run),\
                    patch.object(OffroadController,'command',instrumented_command(old_command,args.variant,rows,counts)):
                parent.run_case(child,CASE)
            returned=True
        except BaseException:
            write(out/'runner_failure.json',dict(iteration='I-94',variant=args.variant,traceback=traceback.format_exc(),counts=counts))
            raise
        finally:
            if traces:
                capture=traces[0].save(out/'substeps.npz');write(out/'capture_receipt.json',capture)
            with (out/'hold_rows.jsonl').open('x') as f:
                for row in rows:f.write(json.dumps(safe(row),sort_keys=True,allow_nan=False)+'\n')
            write(out/'diagnostic_metadata.json',dict(iteration='I-94',variant=args.variant,original_native_returned=returned,
                counts=counts,settings=SETTINGS,no_full_route_completion_claim=True,
                original_inner_metadata_override='ChildI76nominal133s metadata inherited. OuterI94definesphysical45s,.6operatingbelts,andestimatorholdhook.'))
    inner=child/'campaign/runs'/CASE
    job=dict(expected_rows=9001,duration_s=45.)
    integrity=i91.inspect_precision(inner/'precision.npz',job)
    assert integrity['physical_horizon_reached']
    assert counts==dict(estimator=9001,observer=9001,preview=9001,commands=9001)
    assert capture['substep_rows']==12500 and capture['metadata']['completed_holds']==2500 and capture['metadata']['failed_holds']==0
    if args.variant=='native':
        parity=compare_native(inner/'precision.npz');write(out/'parity_receipt.json',parity)
        if not parity['passed']:raise AssertionError('Instrumentation changed all79 native I91 prefix')
        assert not any(row['intervention_active'] for row in rows)
    else:
        parity=None
        assert any(row['intervention_active'] for row in rows)
    capacity.verify_operating_cap(state['workspace'],state['physical'],state['mirror'],.6,state['config_sha'])
    assert parent.design_identity(state['workspace'].design)==state['bank_identity']
    preflight(protocol_path)
    summary=json.loads((inner/'summary.json').read_text())
    write(out/'outcome.json',dict(iteration='I-94',variant=args.variant,protocol_sha256=sha(protocol_path),
        case_id=CASE,physical_horizon_reached=True,actual_end_s=45.,precision_rows=9001,
        native_all79_prefix_exact=parity['passed'] if parity else None,integrity_passed=True,
        physical_failure=summary.get('failure'),first_intervention_s=next((row['time_s'] for row in rows if row['intervention_active']),None),
        suppressed_rows=sum(row['intervention_active'] for row in rows),source_inputs_unchanged=True,
        acceptance_not_automatic=True,no_full_route_completion_claim=True))
    write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):dict(bytes=p.stat().st_size,sha256=sha(p))
        for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
    print(json.dumps(safe(dict(iteration='I-94',variant=args.variant,completed=True,precision_rows=9001,
        native_all79_prefix_exact=parity['passed'] if parity else None,substeps=12500))),flush=True)


if __name__=='__main__':main()
