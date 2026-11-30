"""I113 fixed native baseline demonstrations; no controller policy changes."""
from contextlib import ExitStack,nullcontext
from datetime import datetime,timezone
from pathlib import Path
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,shutil,sys,time,traceback
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I109=ROOT/'results/simple_terrain_handoff_20261129'

def module(path,name):
 spec=importlib.util.spec_from_file_location(name,path);value=importlib.util.module_from_spec(spec);sys.modules[name]=value;spec.loader.exec_module(value);return value
native=module(I109/'runner/run_case.py','_i113_immutable_i109_native')
parent,capacity,safe,write=native.parent,native.capacity,native.safe,native.write
SEED_CACHE,SEED_CACHE_SHA,HELPER=native.SEED_CACHE,native.SEED_CACHE_SHA,native.HELPER
DURATIONS={'straight':32.5,'s':56.,'eight':139.}
JOBS=[dict(job_id=f'{terrain}_{route}_N',terrain_id=terrain,route_id=route,variant='N',physical_stop_s=DURATIONS[route],expected_rows=int(round(DURATIONS[route]/.005))+1,phase_rad=-1.,yaw_deg=113. if terrain=='mars' else 0.,capture_substeps=terrain=='flat' and route=='straight') for route in ('straight','s','eight') for terrain in ('flat','bank','mars')]
SETTINGS=dict(iteration='I-113',jobs=JOBS,control_dt_s=.005,physics_dt_s=.001,goal_hold_s=10.,parameters=dict(mode='hardware',rolling_allocation='least_squares',track_contact_point=False),design_bounds=[1.5,.6,.6,.3,.3],operating_bounds=[1.5,.6,.6,.6,.6],lead='flat_straight_N',lead_I109_all50_exact_required=True,no_controller_or_default_change=True,no_old_Mars_parity_claim=True,information='Exact simulated body/encoder state, original momentum observer/inferred contacts and native120ms local geometric preparation; physical terrain/contact truth onlysetup/evaluation.',logging='All9 original50 precision fields and5ms actualheld-input ledgers; full1ms trace leadonly, original1ms Gazebo physics allcases. No force-causality experiment.')

def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return h.hexdigest()
def binding(path):return dict(bytes=Path(path).stat().st_size,sha256=sha(path))
def fixture_module():return module(BASE/'fixture/terrain_route.py','_i113_fixture')
def job_for(job_id):
 choices=[x for x in JOBS if x['job_id']==job_id]
 if len(choices)!=1:raise ValueError('Exactly one frozen I113 job required')
 return choices[0]
def preflight(protocol_path,job_id):
 protocol=json.loads(Path(protocol_path).read_text());job=job_for(job_id)
 if protocol.get('iteration')!='I-113' or protocol['runner_settings']!=SETTINGS:raise ValueError('Exact frozen I113 settings required')
 for group in ('source_sha256','input_sha256'):
  for name,digest in protocol[group].items():
   if sha(ROOT/name)!=digest:raise ValueError('Frozen source/input changed: '+name)
 if sha(SEED_CACHE)!=SEED_CACHE_SHA:raise ValueError('Original gain seed cache changed')
 if SETTINGS['parameters']!=native.old.i91.SETTINGS['original_parameters']:raise ValueError('Original native controller parameters required')
 fixture=fixture_module();route=fixture.make_route(job['route_id'],job['terrain_id']);site=fixture.site_spec(job['terrain_id'])
 if route.spec()!=protocol['route_specs'][job_id] or safe(fixture.world_options(job['terrain_id']))!=protocol['world_options'][job['terrain_id']]:raise ValueError('Frozen route/world options changed')
 if fixture.make_terrain(job['terrain_id']).spec()!=protocol['terrain_specs'][job['terrain_id']]:raise ValueError('Frozen terrain changed')
 if float(site['initial_yaw_deg'])!=job['yaw_deg'] or abs(route.start_s+route.duration_s+10.-job['physical_stop_s'])>1e-10:raise ValueError('Frozen frame/clock changed')
 return protocol,job

def compare_lead(path,original=None):
 original=I109/'campaign/flat_N/precision.npz' if original is None else Path(original)
 with np.load(original,allow_pickle=False) as a,np.load(path,allow_pickle=False) as b:
  if set(a.files)!=set(b.files) or len(a.files)!=50:raise AssertionError('Original50 precision fields required')
  checks={key:a[key].dtype==b[key].dtype and a[key].shape==b[key].shape and a[key].tobytes()==b[key].tobytes() for key in a.files}
 return dict(passed=all(checks.values()),field_count=50,fields=checks,original_sha256=sha(original),no_terminal_mask_exception=True,scope='Full32.5s flatstraight originalI109 native all50 byte parity only. No oldMars/S/eight parity claim.')

def inspect_precision(path,job):
 with np.load(path,allow_pickle=False) as z:p={key:z[key].copy() for key in z.files}
 n=len(p['time_s']);assert 0<n<=job['expected_rows'] and len(p)==50
 for key in ('exact_qpos','exact_qvel','exact_requested','exact_applied','exact_previous_applied','exact_input_bounds'):assert len(p[key])==n and np.isfinite(p[key]).all(),key
 bounds=np.tile(SETTINGS['operating_bounds'],(n,1));np.testing.assert_array_equal(p['exact_input_bounds'],bounds)
 np.testing.assert_array_equal(p['exact_applied'],np.clip(p['exact_requested'],-bounds,bounds));np.testing.assert_array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
 np.testing.assert_array_equal(p['time_s'],p['truth_time_s']);np.testing.assert_allclose(p['time_s'],np.arange(n)*.005,atol=1e-8,rtol=0)
 for key in ('no_truth_or_terrain_read_during_command','native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','mirror_previous_applied_matches_physical'):assert np.all(p[key]),key
 assert np.all(p['native_observer_update_count']==1) and not np.any(p['exact_heading_command'])
 np.testing.assert_array_equal(p['command_held_after_row'],np.arange(n)<n-1)
 return dict(rows=n,fields=len(p),end_s=float(p['time_s'][-1]),physical_horizon_reached=n==job['expected_rows'] and abs(p['time_s'][-1]-job['physical_stop_s'])<1e-8)

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--protocol',type=Path,required=True);ap.add_argument('--job',choices=[x['job_id'] for x in JOBS],required=True);ap.add_argument('--output',type=Path);ap.add_argument('--preflight-only',action='store_true');ap.add_argument('--run',action='store_true');args=ap.parse_args()
 protocol_path=args.protocol.resolve();protocol,job=preflight(protocol_path,args.job)
 if args.preflight_only:print(json.dumps(dict(passed=True,physics_run=False,job=job)));return
 if not args.run or args.output is None:raise ValueError('Explicit --run and fresh --output required')
 out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
 for name in protocol['source_sha256']:
  target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
 shutil.copy2(protocol_path,out/'protocol.json');write(out/'registered_before_physics.json',dict(iteration='I-113',job=job,utc=datetime.now(timezone.utc).isoformat(),protocol_sha256=sha(protocol_path),native_output_policy_unchanged=True,completion_is_not_acceptance=True,setup_scope='World generation/geometry checks/ground contact presses precede controlled episode and are not demonstration episodes.'))
 from spherical_wheel.gazebo.experiments import GazeboWorkspace,run_gazebo
 from spherical_wheel.offroad_control import OffroadController,OffroadParams
 import spherical_wheel.offroad_experiments as experiments
 import spherical_wheel.gazebo.experiments as gx
 fixture=fixture_module();terrain=fixture.make_terrain(job['terrain_id']);path=fixture.make_route(job['route_id'],job['terrain_id'])
 with native.episode_lifecycle(out) as lifecycle:
  workspace=GazeboWorkspace(directory=out/'workspace',seed_cache=SEED_CACHE,**fixture.world_options(job['terrain_id']));lifecycle['workspace']=workspace
  if sha(workspace.cache_path)!=SEED_CACHE_SHA or not workspace.design.metadata['cache_loaded']:raise AssertionError('Original gain cache mustload withoutredesign')
  identity=parent.design_identity(workspace.design)
  write(out/'runtime_before_physics.json',dict(job=job,route=path.spec(),terrain=terrain.spec(),site=fixture.site_spec(job['terrain_id']),world_options=fixture.world_options(job['terrain_id']),gain_cache_sha256=sha(workspace.cache_path),gain_bank_numeric_sha256=identity,control_dt_s=.005,physics_dt_s=.001,simulator=gx.GAZEBO_VERSIONS))
  original_class=gx.GazeboPlant
  with patch.object(gx,'GazeboPlant',lambda *a,**k:native.construct_tracked(original_class,lifecycle,*a,**k)):physical=workspace.plant(terrain)
  mirror=workspace.mirror();geometry=fixture.verify_generated_world(job['terrain_id'],physical.world_info)
  write(out/'ground_verification_before_episode.json',dict(ground_kind=physical.ground_kind,world_info=physical.world_info,ground_check=physical.ground_check,geometry_contract=geometry,scope='Pre-episode fixed setup checks; no online terrain/solver truth.'))
  config_sha=capacity.apply_operating_cap(workspace,physical,mirror,.6);capacity.verify_operating_cap(workspace,physical,mirror,.6,config_sha)
  write(out/'capacity_before_controller.json',dict(design_bounds=workspace.design.designer.bounds,physical_bounds=physical.bounds,mirror_bounds=mirror.bounds,config_sha256=config_sha,gain_bank_numeric_sha256=identity))
  trace=None
  if job['capture_substeps']:
   trace=module(HELPER,'_i113_immutable_substep_trace').SubstepTrace(physical,start_s=0.,end_s=job['physical_stop_s']);lifecycle['trace']=trace
  rows,truths,holds=[],[],[];counts=dict(commands=0,estimator=0,observer=0,preview=0);begun=time.monotonic();native_command=OffroadController.command;native_measure=experiments.measure_contact
  def measured(plant):
   value=native_measure(plant);truths.append(parent.truth_row(plant,value));return value
  def command(controller,xy,velocity,acceleration):
   assert controller.plant is mirror and mirror.ground is None and mirror.terrain is None and mirror.data.ncon==0 and controller.design is workspace.design
   np.testing.assert_array_equal(mirror.data.qpos,physical.data.qpos);np.testing.assert_array_equal(mirror.data.qvel,physical.data.qvel);np.testing.assert_array_equal(mirror.last_input,physical.last_input);assert mirror.data.time==physical.data.time
   previous=mirror.last_input.copy();nominal=controller.nominal_joints.copy();calls=dict(estimator=0,observer=0,preview=0)
   methods={name:getattr(obj,method) for name,obj,method in [('estimator',controller.estimator,'update'),('observer',controller.observer,'update'),('preview',controller.synchronizer,'preview')]}
   def counted(name):
    def invoke(*a,**k):calls[name]+=1;return methods[name](*a,**k)
    return invoke
   with ExitStack() as guards:
    for name in parent.GUARDS:guards.enter_context(patch(name,parent.forbidden))
    guards.enter_context(patch.object(physical,'contact_records',parent.forbidden))
    for name in ('height','heights_at','normal_at','closest_point','evaluate','_plane'):
     if hasattr(terrain,name):guards.enter_context(patch.object(terrain,name,parent.forbidden))
    for name,obj,method in [('estimator',controller.estimator,'update'),('observer',controller.observer,'update'),('preview',controller.synchronizer,'preview')]:guards.enter_context(patch.object(obj,method,counted(name)))
    applied,info=native_command(controller,xy,velocity,acceleration);parent.assert_native_feedback(controller,info,xy,acceleration)
   assert calls==dict(estimator=1,observer=1,preview=1)
   requested=np.asarray(info['requested']).copy();applied=np.asarray(applied).copy();np.testing.assert_array_equal(applied,np.clip(requested,-mirror.bounds,mirror.bounds))
   row=dict(time_s=float(mirror.data.time),exact_qpos=mirror.data.qpos.copy(),exact_qvel=mirror.data.qvel.copy(),exact_applied=applied,exact_previous_applied=previous,exact_requested=requested,exact_nominal_joints_before=nominal,exact_reference_xy=np.asarray(xy).copy(),exact_reference_velocity_m_s=np.asarray(velocity).copy(),exact_reference_acceleration_m_s2=np.asarray(acceleration).copy(),exact_observer_wrench=np.r_[controller.observer.wrench()],exact_observer_generalized=controller.observer.generalized.copy(),exact_observer_interval_mean=controller.observer.interval_mean.copy(),exact_estimated_normal=np.asarray(info['estimate']['normal']).copy(),exact_effective_phase_rad=float(info['effective_phase_rad']),exact_drive_fade=float(info['drive_fade']),native_observer_update_count=calls['observer'],native_feedback_boundary_verified=True,declared_output_boundary_verified=True,original_native_output_policy_unchanged=True,mirror_previous_applied_matches_physical=True,no_truth_or_terrain_read_during_command=True,exact_heading_reference_rad=float(controller.heading_reference),exact_heading_error_rad=float(info['heading_error_rad']))
   row.update({'exact_'+key:np.asarray(info[key]).copy() for key in parent.INFO_FIELDS});rows.append(row)
   for name in calls:counts[name]+=calls[name]
   counts['commands']+=1
   if len(rows)%400==0:print(json.dumps(dict(job=job['job_id'],time_s=row['time_s'],elapsed_s=time.monotonic()-begun)),flush=True)
   return applied,info
  log=summary=None
  try:
   lifecycle['episode_started']=True
   with ExitStack() as stack:
    if trace is not None:stack.enter_context(trace.instrument())
    original_step=physical.step
    def held_step(applied,disturbance=None):
     assert rows;np.testing.assert_array_equal(applied,rows[-1]['exact_applied']);before=float(physical.data.time)
     value=original_step(applied,disturbance);after=float(physical.data.time)
     assert abs(after-before-.005)<1e-8;np.testing.assert_array_equal(physical.last_input,applied)
     holds.append(dict(start_time_s=before,end_time_s=after,actual_applied=np.asarray(physical.last_input).copy()));return value
    stack.enter_context(patch.object(physical,'step',held_step));stack.enter_context(patch.object(OffroadController,'command',command));stack.enter_context(patch.object(experiments,'measure_contact',measured))
    log,summary=run_gazebo(workspace,terrain,path,OffroadParams(**SETTINGS['parameters']),phase=job['phase_rad'],yaw_deg=job['yaw_deg'],duration_s=job['physical_stop_s'],balanced_lean=True,settle_s=10.,record_diagnostics=True)
  except BaseException:write(out/'runner_failure.json',dict(traceback=traceback.format_exc(),counts=counts,completed_holds=len(holds)));raise
  finally:
   if trace is not None:write(out/'capture_receipt.json',dict(enabled=True,**trace.save(out/'substeps.npz')))
   else:write(out/'capture_receipt.json',dict(enabled=False,scope='5ms actualhold/state/contacttruth ledger; original1ms physics without fullsubstep recording. No force-causality claim.'))
   np.savez_compressed(out/'held_inputs.npz',start_time_s=np.asarray([x['start_time_s'] for x in holds]),end_time_s=np.asarray([x['end_time_s'] for x in holds]),actual_applied=np.asarray([x['actual_applied'] for x in holds]).reshape(-1,5))
  if not(len(rows)==len(truths)==len(log['time_s'])):raise AssertionError('Command/truth/log clocks disagree')
  precision={key:np.asarray([row[key] for row in rows]) for key in rows[0]};precision.update({key:np.asarray([row[key] for row in truths]) for key in truths[0]});precision['command_held_after_row']=np.arange(len(rows))<len(rows)-1;np.savez_compressed(out/'precision.npz',**precision)
  summary['baseline_demonstration']=dict(iteration='I-113',job=job,native_output_policy_unchanged=True,source_boundary=SETTINGS['information'],no_default_change=True,no_old_Mars_parity_claim=True,legacy_progress_fields_scope='Legacy along/cross summary projects onto initial path.direction; curved-route official tracking mustuse recordedqpos and analyticalroute.');experiments.save_run(out,log,summary,terrain)
  integrity=inspect_precision(out/'precision.npz',job);assert counts==dict(commands=integrity['rows'],estimator=integrity['rows'],observer=integrity['rows'],preview=integrity['rows']) and len(holds)==integrity['rows']-1
  np.testing.assert_array_equal(np.asarray([x['actual_applied'] for x in holds]).reshape(-1,5),precision['exact_applied'][:-1])
  parity=None
  if job['job_id']==SETTINGS['lead']:
   parity=compare_lead(out/'precision.npz');write(out/'native_I109_all50_receipt.json',parity)
   if not(parity['passed'] and integrity['physical_horizon_reached']):raise AssertionError('Lead mustcomplete andmatch all50 I109 arrays')
  if trace is not None:assert trace.failed_holds==0 and trace.completed_holds==len(holds)
  capacity.verify_operating_cap(workspace,physical,mirror,.6,config_sha);assert parent.design_identity(workspace.design)==identity;preflight(protocol_path,job['job_id'])
  write(out/'outcome.json',dict(iteration='I-113',job_id=job['job_id'],job=job,recording_saved=True,integrity_passed=True,physical_horizon_reached=integrity['physical_horizon_reached'],actual_end_s=integrity['end_s'],precision_rows=integrity['rows'],precision_fields=integrity['fields'],physical_failure=summary.get('failure'),lead_I109_all50_exact=parity['passed'] if parity else None,source_inputs_unchanged=True,native_output_policy_unchanged=True,protocol_sha256=sha(protocol_path),completion_is_not_acceptance=True,no_default_change=True))
  write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):binding(p) for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
  print(json.dumps(safe(dict(job=job['job_id'],recording_saved=True,integrity_passed=True,physical_horizon_reached=integrity['physical_horizon_reached'],rows=integrity['rows'],physical_failure=summary.get('failure')))),flush=True)
if __name__=='__main__':main()
