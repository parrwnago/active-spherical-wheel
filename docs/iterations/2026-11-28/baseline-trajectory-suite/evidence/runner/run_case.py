"""I91 fixed I82 B060 baseline across frozen I76 route/phase cases.

Only the already-selected .60 operating belt cap is applied after original
.30 design construction. No controller/reference/gain/estimator candidate.
The unchanged I76 harness retains its contact-truth boundary and79 fields.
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

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
OLD=ROOT/'results/tangent_heading_routes_20261127'
I82=ROOT/'results/current_belt_capacity_20261128'
LEAD='eight_m100_N'
BASE_BOUNDS=np.array([1.5,.6,.6,.3,.3])
OPERATING_BOUNDS=np.array([1.5,.6,.6,.6,.6])


def cases():
    values=[dict(case_id=f'{route}_{label}_N',route_id=route,phase_rad=angle,
        phase_label=label,policy='N',yaw_deg=158. if route=='eight' else 113.,
        duration_s=133. if route=='eight' else 45.,
        expected_rows=26601 if route=='eight' else 9001,
        terrain_category='rough_stress' if route=='eight' else 'moderate')
        for route in ('straight','arc','eight')
        for label,angle in [('m100',-1.),('p030',.3),('p090',.9)]]
    return [next(x for x in values if x['case_id']==LEAD)]+[x for x in values if x['case_id']!=LEAD]


SETTINGS=dict(iteration='I-91',selected_baseline='I82 B060 original native N',
    design_bounds=BASE_BOUNDS.tolist(),operating_bounds=OPERATING_BOUNDS.tolist(),
    control_dt_s=.005,physics_dt_s=.001,cases=cases(),lead_case_id=LEAD,
    no_substep_capture=True,no_controller_or_default_change=True,
    original_parameters=dict(mode='hardware',rolling_allocation='least_squares',track_contact_point=False))


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def safe(v):
    if isinstance(v,dict):return {str(k):safe(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [safe(x) for x in v]
    if isinstance(v,np.ndarray):return safe(v.tolist())
    if isinstance(v,np.generic):return safe(v.item())
    if isinstance(v,Path):return str(v)
    if isinstance(v,float) and not np.isfinite(v):return None
    return v


def write(path,value):
    with Path(path).open('x') as f:json.dump(safe(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def print_receipt(value):
    print(json.dumps(safe(value),sort_keys=True,allow_nan=False),flush=True)


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);result=importlib.util.module_from_spec(spec)
    sys.modules[name]=result;spec.loader.exec_module(result);return result


capacity=module(I82/'runner/run_case.py','_i91_original_i82_capacity')


def job_for(protocol,case_id):
    if protocol.get('iteration')!='I-91' or protocol.get('runner_settings')!=SETTINGS:
        raise ValueError('I91 fixed nine-case baseline settings required')
    jobs=[x for x in SETTINGS['cases'] if x['case_id']==case_id]
    if len(jobs)!=1:raise ValueError('One of the nine native baseline case IDs required')
    return jobs[0]


def preflight(path,case_id):
    p=json.loads(Path(path).read_text());job=job_for(p,case_id)
    for key in ('source_sha256','input_sha256'):
        for name,expected in p[key].items():
            if sha(ROOT/name)!=expected:raise ValueError('I91 frozen source/input changed: '+name)
    # Verify inherited mechanics/routes/cache/binary against their original registry.
    capacity.preflight(I82/'protocol/frozen_stage01/protocol.json','B060')
    old=json.loads((OLD/'protocol/protocol.json').read_text())
    original_job=next(x for x in old['cases'] if x['case_id']==case_id)
    for key in ('route_id','policy','phase_rad','yaw_deg','duration_s'):
        if original_job[key]!=job[key]:raise ValueError('Original I76 case changed: '+key)
    for source in [Path(__file__).resolve(),HERE/'settings.json',I82/'runner/run_case.py',OLD/'campaign_tools/run_case.py']:
        name=str(source.relative_to(ROOT));expected=p['source_sha256'].get(name,p['input_sha256'].get(name))
        if expected!=sha(source):raise ValueError('Runner dependency not bound: '+name)
    return p,job


def require_baseline(path):
    if path is None:raise ValueError('Nonlead cases require the completed exact lead baseline')
    p=Path(path);out=json.loads((p/'outcome.json').read_text())
    if not(out.get('case_id')==LEAD and out.get('baseline_all79_exact') and out.get('post_run_integrity_passed') and out.get('physical_horizon_reached')):
        raise ValueError('Completed exact all79 lead baseline required before other cases')
    return out


def arrays(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def compare_lead(original,produced):
    a,b=arrays(original),arrays(produced)
    if set(a)!=set(b) or len(b)!=79:raise AssertionError('All79 original fields required')
    fields={}
    for key in a:
        left,right=a[key],b[key]
        fields[key]=(left.shape==right.shape and left.dtype==right.dtype and left.tobytes()==right.tobytes())
    return dict(iteration='I-91',baseline='I82 B060',baseline_all79_exact=all(fields.values()),
        fields=fields,original_rows=len(a['time_s']),recorded_rows=len(b['time_s']),
        full_route_no_terminal_mask_exception=True)


def inspect_precision(path,job):
    p=arrays(path);n=len(p['time_s'])
    if len(p)!=79 or n<1 or n>job['expected_rows']:raise AssertionError('Wrong79field/native horizon export')
    for name in ('exact_qpos','exact_qvel','exact_applied','exact_requested','exact_previous_applied','exact_input_bounds'):
        if len(p[name])!=n or not np.isfinite(p[name]).all():raise AssertionError('Invalid precision field '+name)
    if not np.array_equal(p['exact_input_bounds'],np.tile(OPERATING_BOUNDS,(n,1))):raise AssertionError('Wrong operating bounds')
    if not np.array_equal(p['exact_applied'],np.clip(p['exact_requested'],-OPERATING_BOUNDS,OPERATING_BOUNDS)):
        raise AssertionError('Final actual commands do not match original clipping')
    if not np.array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1]):raise AssertionError('Previous-command clock mismatch')
    if not np.all(p['no_truth_or_terrain_read_during_command']) or not np.all(p['native_feedback_boundary_verified']):
        raise AssertionError('Original native feedback/measurement guards failed')
    if not np.all(p['native_observer_update_count']==1):raise AssertionError('Wrong observer call count')
    if np.any(p['exact_heading_command']):raise AssertionError('Free-heading native baseline changed')
    np.testing.assert_allclose(p['time_s'],np.arange(n)*.005,atol=1e-8,rtol=0)
    return dict(rows=n,end_s=float(p['time_s'][-1]),physical_horizon_reached=n==job['expected_rows'] and abs(p['time_s'][-1]-job['duration_s'])<=1e-8)


def run(args):
    protocol,job=preflight(args.registration,args.case)
    if args.preflight_only:
        print(json.dumps(dict(iteration='I-91',case=job,passed=True,physics_run=False)));return
    if not args.run or args.output is None:raise ValueError('Use --run with NEW --output')
    if args.case!=LEAD:require_baseline(args.baseline)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(args.registration,out/'registration.json')
    write(out/'registered_before_physics.json',dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),
        case=job,registration_sha256=sha(args.registration),settings=SETTINGS,
        scope='Fixed selected I82B060 baseline, no policy candidate. Original I76 inner metadata are inherited; outer I91 defines actual operating bounds.',
        measurement_boundary='Exact simulated q/v and prior actual input; live contacts/normal/load inferred, physical contacts/terrain evaluation-only.'))
    child=out/'child'
    for folder,names in dict(adapter=['tangent_heading_adapter.py'],runtime=['route.py','heading_reference.py'],protocol=['protocol.json']).items():
        (child/folder).mkdir(parents=True)
        for name in names:shutil.copyfile(OLD/folder/name,child/folder/name)
    parent=module(OLD/'campaign_tools/run_case.py','_i91_unchanged_i76_parent')
    parent.BOUNDS=OPERATING_BOUNDS.copy()
    from spherical_wheel.offroad_control import OffroadController
    from spherical_wheel.gazebo.experiments import GazeboWorkspace
    old_plant,old_mirror=GazeboWorkspace.plant,GazeboWorkspace.mirror
    old_command=OffroadController.command
    state,counts={'configured':False,'cap':.6},{}
    returned=False
    try:
        def plant(workspace,terrain):
            obj=old_plant(workspace,terrain)
            if 'physical' in state and state['physical'] is not obj:raise AssertionError('Only original physical plant allowed')
            state.update(workspace=workspace,physical=obj)
            return obj
        def mirror(workspace):
            obj=old_mirror(workspace)
            if 'physical' not in state:raise AssertionError('Physical plant must precede mirror')
            if not state['configured']:
                identity=parent.design_identity(workspace.design)
                config_sha=capacity.apply_operating_cap(workspace,state['physical'],obj,.6)
                if identity!=parent.design_identity(workspace.design):raise AssertionError('Original gains changed')
                state.update(mirror=obj,config_sha=config_sha,bank_identity=identity,configured=True)
                write(out/'capacity_before_controller.json',dict(iteration='I-91',case_id=args.case,
                    design_bounds=workspace.design.designer.bounds,physical_operating_bounds=state['physical'].bounds,
                    mirror_operating_bounds=obj.bounds,config_sha256=config_sha,bank_numeric_sha256=identity,
                    applied_after_design_before_live_controller=True,design_config_belt_cap_m_s=.3))
            elif obj is not state['mirror']:raise AssertionError('Original mirror replaced')
            capacity.verify_operating_cap(workspace,state['physical'],obj,.6,state['config_sha'])
            return obj
        with ExitStack() as stack:
            stack.enter_context(patch.object(GazeboWorkspace,'plant',plant))
            stack.enter_context(patch.object(GazeboWorkspace,'mirror',mirror))
            stack.enter_context(patch.object(OffroadController,'command',capacity.counted_command(old_command,state,counts)))
            parent.run_case(child,args.case)
        returned=True
        inner=child/'campaign/runs'/args.case
        summary=json.loads((inner/'summary.json').read_text());provenance=json.loads((inner/'provenance.json').read_text())
        precision=inspect_precision(inner/'precision.npz',job)
        if counts!=dict(commands=precision['rows'],previews=precision['rows']):raise AssertionError('Wrong native command/preview counts')
        capacity.verify_operating_cap(state['workspace'],state['physical'],state['mirror'],.6,state['config_sha'])
        if parent.design_identity(state['workspace'].design)!=state['bank_identity']:raise AssertionError('Gain bank changed')
        baseline_exact=None
        if args.case==LEAD:
            baseline=I82/'campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz'
            comparison=compare_lead(baseline,inner/'precision.npz');write(out/'baseline_comparison.json',comparison)
            baseline_exact=comparison['baseline_all79_exact']
            if not baseline_exact:raise AssertionError('Lead fixed baseline does not reproduce all79 oldB060fields')
        preflight(args.registration,args.case)
        write(out/'capacity_receipt.json',dict(iteration='I-91',case_id=args.case,
            design_bounds=state['workspace'].design.designer.bounds,physical_operating_bounds=state['physical'].bounds,
            mirror_operating_bounds=state['mirror'].bounds,config_sha256=state['config_sha'],bank_numeric_sha256=state['bank_identity'],
            ordinary_design_sha256=provenance['ordinary_design_sha256'],bank_file_sha256=provenance['fixed_bank_bytes_sha256'],
            config_and_design_unchanged=True,native_command_preview_counts=counts,no_substep_instrumentation=True))
        write(out/'outcome.json',dict(iteration='I-91',case_id=args.case,runner_recording_completed=True,
            native_run_returned=True,post_run_integrity_passed=True,baseline_all79_exact=baseline_exact,
            physical_horizon_reached=precision['physical_horizon_reached'],actual_end_s=precision['end_s'],
            recorded_rows=precision['rows'],physical_failure=summary.get('failure'),inherited_summary_completed=bool(summary['completed']),
            controller_or_default_changed=False,acceptance_not_automatic=True,
            qualification='Physical early stops remain scientific outcomes, separately from process and record integrity.'))
        write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):dict(bytes=p.stat().st_size,sha256=sha(p))
            for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
        print_receipt(dict(case=args.case,recording_completed=True,physical_horizon_reached=precision['physical_horizon_reached'],
            rows=precision['rows'],physical_failure=summary.get('failure'),baseline_all79_exact=baseline_exact))
    except BaseException:
        write(out/'runner_failure.json',dict(iteration='I-91',case_id=args.case,native_run_returned=returned,
            counts=counts,traceback=traceback.format_exc(),scope='Harness/runtime/integrity failure; partial/physical outputs retained. No automatic policy retry.'))
        raise


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--registration',type=Path,required=True)
    ap.add_argument('--case',choices=[x['case_id'] for x in cases()],required=True);ap.add_argument('--output',type=Path)
    ap.add_argument('--baseline',type=Path);ap.add_argument('--preflight-only',action='store_true');ap.add_argument('--run',action='store_true')
    run(ap.parse_args())


if __name__=='__main__':main()
