"""I112 unchanged current-plane model, offline known-input validation.

Only selected start state/inferences and retrospective actual commands enter
private MuJoCo. No future measured state/normal/contact is supplied inside a
forecast. Original transition resets its OWN integration/warmstart each5ms.
"""
from __future__ import annotations
from datetime import datetime,timezone
from pathlib import Path
from types import SimpleNamespace
import argparse,hashlib,json,sys,traceback
import mujoco
import numpy as np
from spherical_wheel.contact import _clipped_floor_filter
from spherical_wheel.offroad import install_terrain_contact
from spherical_wheel.predictive_model import EstimatedPlanePredictor
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I109=ROOT/'results/simple_terrain_handoff_20261129'
SETTINGS=dict(iteration='I-112',cases=['flat_N','bank_N'],model='unchanged EstimatedPlanePredictor',
    control_dt_s=.005,physics_dt_s=.001,start_tick=1000,last_start_tick=3800,
    short_stride_ticks=1,long_stride_ticks=10,short_anchors_per_case=2801,long_anchors_per_case=281,
    horizons_s=[.005,.5],long_horizon_holds=100,max_plane_offset_m=.003,calibration_iterations=20,
    operating_bounds=[1.5,.6,.6,.6,.6],design_belt_cap_m_s=.3,
    initial_state='selected anchor exact_qpos/exact_qvel only',
    initial_plane='anchor exact_estimated_normal/exact_estimated_contact_point_m/sum exact_estimated_support_loads_N/rollout estimated_friction',
    calibration_command='anchor exact_previous_applied',forecast_commands='exact_applied per original5ms row, retrospective known-input sequence, not an online forecast',
    short_long_reuse='For every tenth dense anchor calibrate once/run100 holds; first hold supplies short result. Other anchors run one hold. Total5602calibrations;562long trajectories share first5ms withshort, not6164independent trials. Allsuccess implies306200private1ms integrationsteps.',
    internal_reset='Original transition resets private integration/warmstart at OWN predicted q/v every5ms; no measured-state or plane reset within horizon.',
    no_future_measured_state_or_estimate=True,no_true_contacts_or_terrain=True,no_Gazebo=True,no_live_controller_or_observer=True,
    contact_timing='Node0 private mj_forward calibration contact state; later nodes capture last1ms native solve contacts after each5ms transition, not freshly forwarded endpoint contacts.',
    failure_policy='Retain every anchor and partial trajectory; calibration miss never excludes. Exceptions fail affected horizon but remaining anchors continue.')
FIELDS=('exact_qpos','exact_qvel','exact_previous_applied','exact_estimated_normal','exact_estimated_contact_point_m','exact_estimated_support_loads_N')
PROXIES=('shell_A_smooth','shell_B_smooth','belt_A_smooth','belt_B_smooth')
FAMILIES=('shell_A','shell_B','belt_A','belt_B','rim_A','rim_B','fork','other')

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return h.hexdigest()
def binding(p):return dict(bytes=Path(p).stat().st_size,sha256=sha(p))
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def save(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def source_binding():
 paths=list((ROOT/'src/spherical_wheel').rglob('*.py'))+list(HERE.glob('*.py'))
 paths += [ROOT/'results/local_balance_response_20261128/prediction/run_predictions.py']
 return {str(p.relative_to(ROOT)):sha(p) for p in sorted(set(paths))}
def case_paths(case):
 if case not in SETTINGS['cases']:raise ValueError('Only fixed flat_N/bank_N inputs allowed')
 d=I109/'campaign'/case
 return dict(precision=d/'precision.npz',rollout=d/'rollout.npz',model=d/'workspace/mirror/model_offroad.xml',config=d/'workspace/mirror/model_config.json')
def input_binding():
 paths=[I109/'campaign/outputs_sealed.json',I109/'protocol/frozen_stage01/protocol.json',HERE/'settings.json',BASE/'protocol/design_scope.json']
 for case in SETTINGS['cases']:
  d=case_paths(case);paths += [d['precision'],d['rollout'],I109/'campaign'/case/'outcome.json']
  paths += [p for p in d['model'].parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts]
 return {str(p.relative_to(ROOT)):sha(p) for p in sorted(set(paths))}
def verify_native_seal_input(seal,path):
 # I109's closed seal explicitly stores paths relative to campaign/, not study/.
 name=str(Path(path).relative_to(I109/'campaign'))
 if name not in seal['files'] or binding(path)!=seal['files'][name]:
  raise ValueError('Original sealed I109 input missing/changed: '+name)

def check_registration(path):
 r=json.loads(Path(path).read_text())
 if r.get('iteration')!='I-112' or r['prediction_settings']!=SETTINGS:raise ValueError('Exact I112 settings registration required')
 for group in ('source_sha256','input_sha256'):
  for name,digest in r[group].items():
   if sha(ROOT/name)!=digest:raise ValueError('Frozen source/input changed: '+name)
 for name,digest in source_binding().items():
  if r['source_sha256'].get(name)!=digest:raise ValueError('Required source not bound: '+name)
 for name,digest in input_binding().items():
  if r['input_sha256'].get(name)!=digest:raise ValueError('Required input not bound: '+name)
 seal=json.loads((I109/'campaign/outputs_sealed.json').read_text())
 for case in SETTINGS['cases']:
  paths=case_paths(case)
  original_inputs=list(paths.values())+[p for p in paths['model'].parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts]
  for p in original_inputs:
   verify_native_seal_input(seal,p)
 return r

def anchor_indices(times):
 t=np.asarray(times,float)
 if t.ndim!=1 or not np.isfinite(t).all() or np.any(np.diff(t)<=0):raise ValueError('Strict finite source clock required')
 ticks=np.arange(SETTINGS['start_tick'],SETTINGS['last_start_tick']+1)
 ids=np.searchsorted(t,ticks*.005-1e-8)
 if np.any(ids>=len(t)) or not np.allclose(t[ids],ticks*.005,atol=1e-8,rtol=0):raise ValueError('Every registered5ms anchor must exist')
 if not np.array_equal(np.diff(ids),np.ones(len(ids)-1,dtype=int)):raise ValueError('Dense native anchors must be consecutive')
 if ids[-1]+100>=len(t) or not np.allclose(t[ids[-1]:ids[-1]+101],t[ids[-1]]+np.arange(101)*.005,atol=1e-8,rtol=0):raise ValueError('Full last long horizon missing')
 return ids

def load_start_inputs(precision,rollout):
 # Only selected anchor q/v/inferences and complete known INPUT history are read.
 with np.load(precision,allow_pickle=False) as z:
  times=z['time_s'].copy();ids=anchor_indices(times)
  starts={key:z[key][ids].copy() for key in FIELDS}
  commands=z['exact_applied'].copy();previous=z['exact_previous_applied'].copy();held=z['command_held_after_row'].copy()
 with np.load(rollout,allow_pickle=False) as z:
  rt=z['time_s'][ids].copy();friction=z['estimated_friction'][ids].copy()
 if not np.array_equal(rt,times[ids].astype(rt.dtype)):raise AssertionError('Serialized same-index estimated-friction clock differs')
 n=len(ids)
 for name,columns in zip(FIELDS,(10,9,5,3,3,4)):
  if starts[name].shape!=(n,columns) or not np.isfinite(starts[name]).all():raise ValueError('Invalid anchor input '+name)
 if not np.isfinite(friction).all() or np.any(friction<0) or np.any(starts['exact_estimated_support_loads_N']<0):raise ValueError('Invalid inferred friction/load')
 used=np.arange(ids[0],ids[-1]+100)
 if not np.all(held[used]) or not np.all(np.isfinite(commands[used])):raise AssertionError('All100 exact input holds required')
 if np.any(abs(commands[used])>np.asarray(SETTINGS['operating_bounds'])):raise AssertionError('Recorded inputs exceed operating caps')
 np.testing.assert_array_equal(previous[used+1],commands[used])
 return dict(starts=starts,source_index=ids,time_s=times[ids].copy(),estimated_friction=friction,
    source_times=times,known_commands=commands,
    clock_alignment=dict(serialization_identity=True,precision_dtype=str(times.dtype),rollout_dtype=str(rt.dtype),no_row_shift=True),
    actual_held_input_proof=dict(all_required_holds_present=True,actual_previous_chain_exact=True,first_source_index=int(used[0]),last_held_source_index=int(used[-1]),no_input_averaging=True))

def model_fingerprint(model):
 h=hashlib.sha256()
 for name in ('body_mass','body_inertia','body_ipos','body_iquat','geom_contype','geom_conaffinity','geom_user','geom_friction','actuator_ctrlrange','actuator_ctrllimited','dof_damping','dof_armature'):
  h.update(name.encode());h.update(np.asarray(getattr(model,name)).tobytes())
 h.update(np.asarray(model.opt.gravity).tobytes());h.update(np.asarray([model.opt.timestep,int(model.opt.disableflags)],float).tobytes())
 return h.hexdigest()
def make_predictor(case):
 paths=case_paths(case);config=json.loads(paths['config'].read_text());model=mujoco.MjModel.from_xml_path(str(paths['model']))
 if not install_terrain_contact(model,config):raise AssertionError('Existing clipped contact installation required')
 model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
 wrapper=SimpleNamespace(model=model,bounds=np.asarray(SETTINGS['operating_bounds']),last_input=np.zeros(5))
 predictor=EstimatedPlanePredictor(wrapper,max_plane_offset_m=.003,calibration_iterations=20)
 floor=predictor.floor_id;visual=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'terrain_visual')
 assert visual>=0 and model.geom_contype[visual]==model.geom_conaffinity[visual]==0
 assert config['contact']['mode']=='analytic_clipped_floor' and config['actuation']['belt_speed_limit_m_s']==.3
 assert (model.nq,model.nv,model.nu)==(10,9,3) and model.opt.timestep==.001
 assert mujoco.get_mjcb_contactfilter() is _clipped_floor_filter and model.body_mocapid[model.geom_bodyid[floor]]>=0
 assert int(model.opt.disableflags)&int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
 assert not int(predictor.model.opt.disableflags)&int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
 for name in PROXIES:
  geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name)
  assert geom>=0 and model.geom_contype[geom]==1 and model.geom_conaffinity[geom]==2
 setup=dict(case=case,model=str(paths['model'].relative_to(ROOT)),config=str(paths['config'].relative_to(ROOT)),source_fingerprint=model_fingerprint(model),
    current_plane_only=True,visual_hfield_masks_zero=True,source_contact_disabled=True,private_contact_enabled=True,clipped_callback_installed=True,
    model_design_belt_cap_m_s=.3,operating_bounds=SETTINGS['operating_bounds'],physics_dt_s=float(model.opt.timestep),mujoco_version=mujoco.__version__)
 return wrapper,predictor,setup

def family(name):
 if name in ('shell_A_smooth','shell_B_smooth'):return name[:7]
 if name.startswith('shell_A'):return 'rim_A'
 if name.startswith('shell_B'):return 'rim_B'
 if name.startswith('belt_A'):return 'belt_A'
 if name.startswith('belt_B'):return 'belt_B'
 if name.startswith('fork') or name=='platform':return 'fork'
 return 'other'
def contact_snapshot(predictor):
 model,data=predictor.model,predictor.data;counts=np.zeros(8,dtype=int);pressure=np.zeros(8);pairs=[]
 for i in range(data.ncon):
  con=data.contact[i];a,b=map(int,con.geom);names=[mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,g) or f'geom_id_{g}' for g in (a,b)]
  robot=b if a==predictor.floor_id else a if b==predictor.floor_id else None
  name='other' if robot is None else family(mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,robot) or '')
  j=FAMILIES.index(name);force=np.zeros(6);mujoco.mj_contactForce(model,data,i,force)
  counts[j]+=1;pressure[j]+=max(0.,float(force[0]));pairs.append(dict(geoms=names,family=name,normal_force_N=float(force[0]),support_floor_pair=robot is not None))
 return counts,pressure,int(data.ncon),pairs

def predict_anchor(wrapper,predictor,row,commands,snapshot=contact_snapshot):
 """One calibration; only own predicted q/v continues through all given holds."""
 q=np.array(row['qpos'],copy=True);v=np.array(row['qvel'],copy=True);original=[q.tobytes(),v.tobytes()]
 commands=np.asarray(commands,float)
 if commands.ndim!=2 or commands.shape[1]!=5 or len(commands) not in (1,100):raise ValueError('One or100 exact5ms commands required')
 wrapper.last_input[:]=row['previous_applied'];source_before=model_fingerprint(wrapper.model)
 poses=[q.copy()];velocities=[v.copy()];contacts=[];calibration=None;failure=None;completed=0
 try:
  calibration=predictor.update(q,v,np.array(row['normal'],copy=True),np.array(row['point'],copy=True),row['load_N'],friction=row['friction'],command=wrapper.last_input)
  np.testing.assert_array_equal(predictor._known_input,row['previous_applied'])
  contacts.append(snapshot(predictor));plane_point=predictor._plane_point.copy();plane_normal=predictor.normal.copy()
  for command in commands:
   next_q,next_v=predictor.transition(q,v,command,.005)
   contact=snapshot(predictor)
   np.testing.assert_array_equal(predictor._plane_point,plane_point);np.testing.assert_array_equal(predictor.normal,plane_normal)
   q,v=next_q,next_v;poses.append(q.copy());velocities.append(v.copy());contacts.append(contact);completed+=1
 except Exception:failure=traceback.format_exc()
 source_unchanged=model_fingerprint(wrapper.model)==source_before
 start_unchanged=original==[np.asarray(row['qpos']).tobytes(),np.asarray(row['qvel']).tobytes()]
 prior_unchanged=np.array_equal(wrapper.last_input,row['previous_applied'])
 if not(source_unchanged and start_unchanged and prior_unchanged):raise AssertionError('Immutable source/start/prior input boundary violated')
 ledger=dict(calibration_success=calibration is not None,calibration=calibration,failure=failure,completed_holds=completed,
    fitted_plane_point=None if calibration is None else predictor._plane_point.copy(),fitted_plane_normal=None if calibration is None else predictor.normal.copy(),
    calibration_command=row['previous_applied'].copy(),source_model_unchanged=source_unchanged,start_arguments_unchanged=start_unchanged,previous_input_unchanged=prior_unchanged)
 return np.asarray(poses),np.asarray(velocities),contacts,ledger

def allocate_result(start,selected,steps):
 n=len(selected);s=start['starts'];ids=start['source_index'][selected];nodes=ids[:,None]+np.arange(steps+1);inputids=nodes[:,:-1]
 r=dict(source_index=ids.copy(),end_source_index=ids+steps,time_s=start['time_s'][selected],horizon_s=np.full(n,steps*.005),horizon_steps=np.full(n,steps,dtype=int),
    node_source_index=nodes,node_time_s=start['source_times'][nodes],replay_source_index=inputids,replay_time_s=start['source_times'][inputids],replay_commands=start['known_commands'][inputids],
    predicted_qpos=np.full((n,steps+1,10),np.nan),predicted_qvel=np.full((n,steps+1,9),np.nan),trajectory_valid=np.zeros((n,steps+1),bool),prediction_success=np.zeros(n,bool),completed_holds=np.zeros(n,int),
    previous_applied=s['exact_previous_applied'][selected],estimated_normal=s['exact_estimated_normal'][selected],estimated_point=s['exact_estimated_contact_point_m'][selected],estimated_load_N=s['exact_estimated_support_loads_N'][selected].sum(axis=1),estimated_friction=start['estimated_friction'][selected],
    fitted_plane_point=np.full((n,3),np.nan),fitted_plane_normal=np.full((n,3),np.nan),plane_offset_m=np.full(n,np.nan),calibrated_normal_load_N=np.full(n,np.nan),normal_load_residual_N=np.full(n,np.nan),
    calibration_success=np.zeros(n,bool),load_fit_bracketed=np.zeros(n,bool),load_fit_within_tolerance=np.zeros(n,bool),source_model_unchanged=np.zeros(n,bool),start_arguments_unchanged=np.zeros(n,bool),
    private_family_names=np.asarray(FAMILIES),private_family_counts=np.full((n,steps+1,8),-1,int),private_pressure_loads_N=np.full((n,steps+1,8),np.nan),private_total_contact_count=np.full((n,steps+1),-1,int))
 return r

def store_result(result,index,q,v,contacts,ledger):
 steps=int(result['horizon_steps'][index]);count=min(steps+1,len(q));completed=min(steps,int(ledger['completed_holds']))
 result['predicted_qpos'][index,:count]=q[:count];result['predicted_qvel'][index,:count]=v[:count];result['trajectory_valid'][index,:count]=True
 result['completed_holds'][index]=completed;result['prediction_success'][index]=ledger['calibration_success'] and completed==steps
 for k,item in enumerate(contacts[:steps+1]):
  counts,pressure,total,_=item;result['private_family_counts'][index,k]=counts;result['private_pressure_loads_N'][index,k]=pressure;result['private_total_contact_count'][index,k]=total
 for key in ('calibration_success','source_model_unchanged','start_arguments_unchanged'):result[key][index]=ledger[key]
 if ledger['calibration_success']:
  result['fitted_plane_point'][index]=ledger['fitted_plane_point'];result['fitted_plane_normal'][index]=ledger['fitted_plane_normal']
  for key in ('plane_offset_m','calibrated_normal_load_N','normal_load_residual_N','load_fit_bracketed','load_fit_within_tolerance'):result[key][index]=ledger['calibration'][key]

def run(args):
 registration=check_registration(args.registration)
 if args.preflight_only:print(json.dumps(dict(iteration='I-112',preflight_passed=True,private_integrations=0)));return
 if not args.run or args.output is None:raise ValueError('Explicit --run --output NEW required')
 out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
 save(out/'registered_before_arrays.json',dict(iteration='I-112',utc=datetime.now(timezone.utc).isoformat(),registration_sha256=sha(args.registration),sources=source_binding(),inputs=input_binding(),future_measured_states_supplied=False,offline_future_inputs_supplied=True,new_Gazebo=False))
 outcomes={}
 for case in SETTINGS['cases']:
  caseout=out/case;caseout.mkdir();paths=case_paths(case);starts=load_start_inputs(paths['precision'],paths['rollout']);wrapper,predictor,setup=make_predictor(case);save(caseout/'model_setup.json',setup)
  short=allocate_result(starts,np.arange(2801),1);long=allocate_result(starts,np.arange(0,2801,10),100)
  with (caseout/'calibration.jsonl').open('x') as f:
   for i,index in enumerate(starts['source_index']):
    s=starts['starts'];row=dict(qpos=s['exact_qpos'][i],qvel=s['exact_qvel'][i],normal=s['exact_estimated_normal'][i],point=s['exact_estimated_contact_point_m'][i],load_N=float(s['exact_estimated_support_loads_N'][i].sum()),friction=float(starts['estimated_friction'][i]),previous_applied=s['exact_previous_applied'][i])
    steps=100 if i%10==0 else 1;commands=starts['known_commands'][index:index+steps].copy()
    q,v,contacts,ledger=predict_anchor(wrapper,predictor,row,commands)
    store_result(short,i,q,v,contacts,ledger)
    if steps==100:store_result(long,i//10,q,v,contacts,ledger)
    record=dict(source_index=int(index),time_s=float(starts['time_s'][i]),attempted_holds=steps,replay_input_sha256=hashlib.sha256(commands.tobytes()).hexdigest(),contact_geometry_pairs_by_node=[c[3] for c in contacts],**ledger)
    f.write(json.dumps(clean(record),sort_keys=True,allow_nan=False)+'\n');f.flush()
    if (i+1)%200==0:print(json.dumps(dict(case=case,anchors_attempted=i+1,total=2801)),flush=True)
  for name,result in (('short',short),('long',long)):np.savez_compressed(caseout/(name+'.npz'),**result)
  save(caseout/'metadata.json',dict(settings=SETTINGS,model_setup=setup,clock_alignment=starts['clock_alignment'],actual_held_input_proof=starts['actual_held_input_proof'],family_names=FAMILIES,source_model_unchanged=model_fingerprint(wrapper.model)==setup['source_fingerprint'],no_endpoint_comparisons=True,source_boundary='Selected start q/v/inferred plane only; future actual commands are retrospective exogenous test inputs, not online information.'))
  outcomes[case]=dict(short_anchors=2801,long_anchors=281,short_successes=int(short['prediction_success'].sum()),long_successes=int(long['prediction_success'].sum()),all_anchors_attempted=True)
 check_registration(args.registration)
 save(out/'outcome.json',dict(iteration='I-112',cases=outcomes,source_inputs_unchanged=True,model_changed=False,new_Gazebo=False,private_MuJoCo_only=True,controller_or_planner_implemented=False,completion_is_not_adequacy=True))
 save(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):binding(p) for p in sorted(out.rglob('*')) if p.is_file()}))
 save(out/'outputs_sealed.json',dict(iteration='I-112',registration_sha256=sha(args.registration),files={str(p.relative_to(out)):binding(p) for p in sorted(out.rglob('*')) if p.is_file()},
    source_inputs_unchanged=True,no_new_Gazebo=True,completion_is_not_adequacy=True))
 print(json.dumps(outcomes),flush=True)
 # Prediction failure is retained and evaluated; runner completion is not adequacy.

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--registration',type=Path,required=True);p.add_argument('--output',type=Path);p.add_argument('--run',action='store_true');p.add_argument('--preflight-only',action='store_true');run(p.parse_args())
