"""Independent I112 MuJoCo-kinematic model-screen reducer, never dynamics."""
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,shutil,traceback,xml.etree.ElementTree as ET
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I109=ROOT/'results/simple_terrain_handoff_20261129';REG=HERE/'registered_stage02/registration.json'
s=importlib.util.spec_from_file_location('i112_independent_kinematics',HERE/'math_checks.py');math=importlib.util.module_from_spec(s);s.loader.exec_module(math)

def bind(path):
 p=Path(path);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def write(path,value):
 with Path(path).open('x') as f:json.dump(clean(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(path):
 with np.load(path,allow_pickle=False) as f:return {k:f[k].copy() for k in f.files}
def sources():return [HERE/name for name in ['verify.py','math_checks.py','test_contracts.py','compare.py']]
def dependencies(model):
 root=ET.parse(model).getroot();c=root.find('compiler');meshdir='' if c is None else c.get('meshdir','');result=[]
 for node in root.findall('./asset/mesh'):
  p=Path(node.get('file'));result.append(p if p.is_absolute() else model.parent/meshdir/p)
 return result

def register():
 REG.parent.mkdir(exist_ok=False);defs=BASE/'evaluation/definitions.json';scope=BASE/'protocol/design_scope.json'
 inputs=[defs,scope,I109/'campaign/outputs_sealed.json'];cases={}
 for case in ['flat_N','bank_N']:
  folder=I109/'campaign'/case;model=folder/'workspace/mirror/model_offroad.xml';physical=folder/'workspace/gazebo/mirror/model.xml';cases[case]=dict(native=folder/'precision.npz',rollout=folder/'rollout.npz',model=model,physical_model=physical,config=model.parent/'model_config.json')
  inputs.extend([*cases[case].values(),folder/'outcome.json',*dependencies(model),*dependencies(physical)])
 source={str(p.relative_to(ROOT)):bind(p) for p in sources()};bound_inputs={str(p.resolve().relative_to(ROOT)):bind(p) for p in inputs}
 for p in sources():q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 write(REG,dict(iteration='I-112',scope='Independent original native flat/bank saved-input model validation. New forecast outcomes not opened; previous I90/I109/I110/I111 outcomes known. No new Gazebo, controller, gain, planner or default changes.',
  source=source,inputs=bound_inputs,definitions=json.loads(defs.read_text()),case_paths={c:{k:str(p.relative_to(ROOT)) for k,p in paths.items()} for c,paths in cases.items()},new_prediction_arrays_opened=False,new_native_numeric_payloads_opened=False,
  method='MuJoCo subtree COM/velocity + named-body worldangular/up kinematics; primary uses analytical articulated COM. Independent RMS/atan2/Rodrigues baseline and strictfloor/status arithmetic. Every declared start/node retained; failed prediction is integrity failure, no valid-subset rescue.',physics_steps_in_verifier=0))
 print(json.dumps(dict(registration=str(REG),sources=len(source),inputs=len(bound_inputs))))

def verify_registration(reg):
 for name,value in {**reg['source'],**reg['inputs']}.items():assert bind(ROOT/name)==value,name

def exact(a,b):
 a,b=np.asarray(a),np.asarray(b)
 return a.shape==b.shape and a.dtype==b.dtype and a.tobytes()==b.tobytes()

def robot_model_identity(controller_model,physical_model):
 """Named robot structure/coordinates only; numeric terrain-body IDs differ."""
 a,b=controller_model,physical_model;checks={}
 checks['state_dimensions']=(a.nq,a.nv)==(b.nq,b.nv)==(10,9)
 for name in ['fork','carrier','shell_A','shell_B']:
  ai=mujoco.mj_name2id(a,mujoco.mjtObj.mjOBJ_BODY,name);bi=mujoco.mj_name2id(b,mujoco.mjtObj.mjOBJ_BODY,name)
  checks[name+'_exists']=ai>=0 and bi>=0
  if ai<0 or bi<0:continue
  for attr in ['body_mass','body_ipos','body_iquat','body_inertia','body_pos','body_quat']:
   checks[name+'_'+attr]=np.array_equal(getattr(a,attr)[ai],getattr(b,attr)[bi])
  ap,bp=int(a.body_parentid[ai]),int(b.body_parentid[bi]);checks[name+'_parent_name']=mujoco.mj_id2name(a,mujoco.mjtObj.mjOBJ_BODY,ap)==mujoco.mj_id2name(b,mujoco.mjtObj.mjOBJ_BODY,bp)
 aj={mujoco.mj_id2name(a,mujoco.mjtObj.mjOBJ_JOINT,j):j for j in range(a.njnt)};bj={mujoco.mj_id2name(b,mujoco.mjtObj.mjOBJ_JOINT,j):j for j in range(b.njnt)}
 checks['joint_names']=set(aj)==set(bj)
 for name in sorted(set(aj)&set(bj)):
  for attr in ['jnt_type','jnt_qposadr','jnt_dofadr','jnt_pos','jnt_axis']:
   checks[str(name)+'_'+attr]=np.array_equal(getattr(a,attr)[aj[name]],getattr(b,attr)[bj[name]])
 return dict(passed=all(checks.values()),checks=checks,scope='Name-resolved robot masses/inertias/frames/jointaxes and q/v addresses; controller and Gazebo XML can differ in numeric terrain-body IDs. No dynamics.')

def alignment(pred,native,condition,definitions):
 rule=definitions['conditions'][condition];N=rule['expected_starts'];L=rule['horizon_steps'];dt=definitions['control_dt_s'];tol=definitions['time_tolerance_s']
 start_ticks=np.arange(round(definitions['start_s']/dt),round(definitions['last_start_s']/dt)+1,round(rule['start_stride_s']/dt),dtype=np.int64)
 ticks=np.rint(native['time_s']/dt).astype(int);index_by_tick={int(k):i for i,k in enumerate(ticks)};ids=np.array([index_by_tick[int(k)] for k in start_ticks]);nodes=ids[:,None]+np.arange(L+1)[None,:];replay=nodes[:,:-1]
 checks=dict(expected_start_count=len(pred['source_index'])==N,source_indices=exact(pred['source_index'],ids),end_source_indices=exact(pred['end_source_index'],ids+L),
  node_indices=exact(pred['node_source_index'],nodes),replay_indices=exact(pred['replay_source_index'],replay),
  start_clocks=np.allclose(pred['time_s'],native['time_s'][ids],atol=tol,rtol=0),node_clocks=np.allclose(pred['node_time_s'],native['time_s'][nodes],atol=tol,rtol=0),
  replay_clocks=np.allclose(pred['replay_time_s'],native['time_s'][replay],atol=tol,rtol=0),
  all_horizons=np.all(abs(pred['horizon_s']-rule['horizon_s'])<=tol) and np.all(pred['horizon_steps']==L),
  trajectory_shapes=pred['predicted_qpos'].shape==(N,L+1,10) and pred['predicted_qvel'].shape==(N,L+1,9),
  initial_qpos=exact(pred['predicted_qpos'][:,0],native['exact_qpos'][ids]),initial_qvel=exact(pred['predicted_qvel'][:,0],native['exact_qvel'][ids]),
  previous_applied=exact(pred['previous_applied'],native['exact_previous_applied'][ids]),actual_fine_replay_commands=exact(pred['replay_commands'],native['exact_applied'][replay]),
  all_source_commands_held=bool(np.all(native['command_held_after_row'][replay])),
  current_estimated_normal=exact(pred['estimated_normal'],native['exact_estimated_normal'][ids]),current_estimated_point=exact(pred['estimated_point'],native['exact_estimated_contact_point_m'][ids]),
  current_estimated_load=exact(pred['estimated_load_N'],native['exact_estimated_support_loads_N'][ids].sum(axis=1)),current_estimated_friction=exact(pred['estimated_friction'],native['estimated_friction'][ids]),
  source_model_unchanged=bool(np.all(pred['source_model_unchanged'])),start_arguments_unchanged=bool(np.all(pred['start_arguments_unchanged'])),
  all_prediction_success=bool(np.all(pred['prediction_success'])),all_holds_completed=bool(np.all(pred['completed_holds']==L)),all_nodes_valid=bool(np.all(pred['trajectory_valid'])),
  all_predicted_states_finite=bool(np.isfinite(pred['predicted_qpos']).all() and np.isfinite(pred['predicted_qvel']).all()),
  unit_predicted_quaternions=bool(np.isfinite(pred['predicted_qpos']).all() and np.all(abs(np.linalg.norm(pred['predicted_qpos'][...,3:7],axis=-1)-1.)<=1e-6)))
 normalized=pred['estimated_normal']/np.linalg.norm(pred['estimated_normal'],axis=1)[:,None]
 checks['fitted_plane_normal_from_current']=np.allclose(pred['fitted_plane_normal'],normalized,atol=1e-12,rtol=0)
 checks['fitted_plane_point_from_current']=np.allclose(pred['fitted_plane_point'],pred['estimated_point']+pred['plane_offset_m'][:,None]*normalized,atol=1e-12,rtol=0)
 return ids,nodes,checks

def kinematic_nodes(fk,q,v):
 shape=q.shape[:-1];result={k:np.full(shape+(3,),np.nan) for k in ['root_position','root_velocity','COM_position','COM_velocity','omega_world','body_up']};errors=np.full(shape,np.nan)
 for index in np.ndindex(shape):
  try:values=fk.state(q[index],v[index])
  except ValueError:continue
  for key in result:result[key][index]=values[key]
  errors[index]=values['world_rate_transform_error']
 return result,errors

def stats(x):
 full=math.vector_statistics(x)
 return {k:full[k] for k in ['rows','valid_rows','rms','maximum','component_mean']}

def dynamic(a,p,rule):
 own={k:v for k,v in rule.items() if k!='units'};own['required_rms_reduction']=own.pop('required_rms_reduction_vs_nochange');g=math.vector_gate(a,p,own)
 a_s,p_s,e_s=stats(a),stats(p),stats(p-a)
 informative=g['informative'];rms_limit=max(rule['rms_floor'],rule['relative_rms']*a_s['rms']) if a_s['rms'] is not None else None
 max_limit=max(rule['max_floor'],rule['relative_max']*a_s['maximum']) if a_s['maximum'] is not None else None
 benefit=(1-rule['required_rms_reduction_vs_nochange'])*a_s['rms'] if a_s['rms'] is not None else None
 return dict(actual_increment=a_s,predicted_increment=p_s,error=e_s,nochange_error=a_s,rms_error_limit=rms_limit,max_error_limit=max_limit,nochange_improvement_error_limit=benefit,
  raw_rms_reduction_vs_nochange=None if e_s['rms'] is None or not a_s['rms'] else 1.-e_s['rms']/a_s['rms'],
  gates=dict(informative_actual_increment=informative,increment_rms_error=bool(e_s['rms'] is not None and rms_limit is not None and e_s['rms']<=rms_limit),increment_max_error=bool(e_s['maximum'] is not None and max_limit is not None and e_s['maximum']<=max_limit),rms_better_than_nochange=None if not informative else bool(e_s['rms'] is not None and e_s['rms']<=benefit)))

def derive(predicted,actual,horizon_steps,dt):
 signal={};N=predicted['root_velocity'].shape[0];L=horizon_steps
 for key,internal in [('root_velocity','root_velocity'),('COM_velocity','COM_velocity'),('world_angular_velocity','omega_world')]:
  start=actual[internal][:,:1]
  signal[key+'_actual_increment']=actual[internal][:,1:]-start;signal[key+'_predicted_increment']=predicted[internal][:,1:]-start;signal[key+'_error']=predicted[internal][:,1:]-actual[internal][:,1:]
 signal['up_direction_error_deg']=math.angle_degrees(predicted['body_up'][:,1:],actual['body_up'][:,1:]);baseline=np.empty((N,L,3))
 for j in range(L):baseline[:,j]=math.constant_rate_up(actual['body_up'][:,0],actual['omega_world'][:,0],(j+1)*dt)
 signal['constant_rate_up_direction_error_deg']=math.angle_degrees(baseline,actual['body_up'][:,1:])
 signal['root_position_error_m']=predicted['root_position'][:,1:]-actual['root_position'][:,1:]
 signal['COM_position_error_m']=predicted['COM_position'][:,1:]-actual['COM_position'][:,1:]
 signal['cross_position_error_m']=signal['root_position_error_m'][...,1]
 signal['constant_velocity_cross_position_error_m']=actual['root_position'][:,:1,1]+actual['root_velocity'][:,:1,1]*np.arange(1,L+1)[None,:]*dt-actual['root_position'][:,1:,1]
 for key,name in [('COM_velocity','COM_velocity'),('COM_position','COM_position'),('world_angular_velocity','omega_world')]:
  signal['actual_'+key]=actual[name][:,1:];signal['predicted_'+key]=predicted[name][:,1:]
 return signal

def summarize(signal,rule,checks,case,condition):
 result=dict(case=case,condition=condition,rows=len(signal['root_velocity_error']),expected_rows=rule['expected_starts'],coverage_complete=False,integrity=checks);accuracy={};info={};lateral={}
 for name in ['root_velocity','COM_velocity','world_angular_velocity']:
  value=dynamic(signal[name+'_actual_increment'][:,-1],signal[name+'_predicted_increment'][:,-1],rule['world_angular_velocity' if name=='world_angular_velocity' else 'velocity']);result[name]=value;info[name]=value['gates']['informative_actual_increment']
  for key in ['increment_rms_error','increment_max_error']:accuracy[name+'_'+key]=value['gates'][key]
  if info[name]:accuracy[name+'_rms_better_than_nochange']=value['gates']['rms_better_than_nochange']
  if name!='world_angular_velocity':lateral[name]={key:stats(signal[name+'_'+key][:,-1,1]) for key in ['actual_increment','predicted_increment','error']}
 for name in ['up_direction_error_deg','constant_rate_up_direction_error_deg','root_position_error_m','COM_position_error_m','cross_position_error_m','constant_velocity_cross_position_error_m']:result[name]=stats(signal[name][:,-1])
 up=result['up_direction_error_deg'];accuracy['up_direction_rms']=up['rms'] is not None and up['rms']<=rule['up_direction_error_deg']['rms_max'];accuracy['up_direction_max']=up['maximum'] is not None and up['maximum']<=rule['up_direction_error_deg']['maximum_max']
 interior={}
 for key in ['root_velocity_error','COM_velocity_error','world_angular_velocity_error','up_direction_error_deg','cross_position_error_m','root_position_error_m','COM_position_error_m']:
  value=signal[key];norm=np.sqrt(np.einsum('...i,...i->...',value,value)) if value.ndim==3 else abs(value)
  interior[key+'_worst_per_start']=stats(np.max(norm,axis=1))
 interior['by_elapsed_node']=[dict(elapsed_s=(j+1)*.005,**{key:stats(signal[key][:,j]) for key in ['root_velocity_error','COM_velocity_error','world_angular_velocity_error','up_direction_error_deg','cross_position_error_m']}) for j in range(rule['horizon_steps'])]
 status='FAIL' if not(all(accuracy.values()) and all(checks.values())) else ('PASS' if all(info.values()) else 'INCONCLUSIVE')
 result.update(coverage_complete=result['rows']==result['expected_rows'],lateral_Y=lateral,accuracy_gates=accuracy,informativeness=info,status=status,interior=interior)
 return result

def static_models():
 reg=json.loads(REG.read_text());verify_registration(reg);out=HERE/'static_models_stage02';out.mkdir(exist_ok=False)
 write(out/'registered_before_compile.json',dict(iteration='I-112',source_registration=bind(REG),source=reg['source'],inputs=reg['inputs'],scope='Name-resolved old controller/Gazebo robot coordinate/mass equality, no state arrays or dynamics.'))
 reports={}
 for case,paths in reg['case_paths'].items():
  a=mujoco.MjModel.from_xml_path(str(ROOT/paths['model']));b=mujoco.MjModel.from_xml_path(str(ROOT/paths['physical_model']));reports[case]=robot_model_identity(a,b)
 verify_registration(reg);write(out/'report.json',dict(iteration='I-112',passed=all(x['passed'] for x in reports.values()),cases=reports,physics_steps=0,numeric_state_arrays_opened=False))
 print(json.dumps(dict(passed=all(x['passed'] for x in reports.values()),cases=list(reports),physics_steps=0)));assert all(x['passed'] for x in reports.values())

def run(args):
 reg=json.loads(REG.read_text());verify_registration(reg);root=args.predictions.resolve();seal=args.prediction_seal.resolve();inputs={str(seal.relative_to(ROOT)):bind(seal)}
 paths={}
 for case in reg['case_paths']:
  paths[case]={name:root/case/(name+'.npz') for name in ['short','long']}
  for path in [*paths[case].values(),root/case/'metadata.json',root/case/'calibration.jsonl']:inputs[str(path.relative_to(ROOT))]=bind(path)
 # Bind exact prediction closure and files before any new numeric payload read.
 sealed=json.loads(seal.read_text());files=sealed.get('files',{})
 for name,value in inputs.items():
  path=ROOT/name
  if path==seal:continue
  choices=[str(path.relative_to(root)),str(path.relative_to(BASE)),str(path.relative_to(ROOT))]
  found=[files[k] for k in choices if k in files]
  if len(found)!=1 or found[0]!=value:raise AssertionError('Prediction file not bound by supplied seal: '+str(path))
 out=args.output.resolve();out.mkdir(exist_ok=False);write(out/'registered_before_arrays.json',dict(iteration='I-112',own_registration=bind(REG),source=reg['source'],static_inputs=reg['inputs'],sealed_prediction_inputs=inputs,no_dynamics=True))
 definitions=reg['definitions'];reports={};allseries={}
 with ExitStack() as guards:
  for name in ['mj_step','mj_step1','mj_step2','mj_forward']:guards.enter_context(patch.object(mujoco,name,side_effect=AssertionError('No dynamics/contact solve in independent verifier')))
  for case,casepaths in reg['case_paths'].items():
   native=load(ROOT/casepaths['native'])
   with np.load(ROOT/casepaths['rollout'],allow_pickle=False) as recorded:native['estimated_friction']=recorded['estimated_friction'].copy()
   model=mujoco.MjModel.from_xml_path(str(ROOT/casepaths['model']));physical=mujoco.MjModel.from_xml_path(str(ROOT/casepaths['physical_model']));identity=robot_model_identity(model,physical);fk=math.Kinematics(model)
   for condition,path in paths[case].items():
    prediction=load(path);ids,nodes,checks=alignment(prediction,native,condition,definitions);rule=definitions['conditions'][condition]
    checks['named_robot_coordinate_identity']=identity['passed']
    actual,actual_errors=kinematic_nodes(fk,native['exact_qpos'][nodes],native['exact_qvel'][nodes]);predicted,pred_errors=kinematic_nodes(fk,prediction['predicted_qpos'],prediction['predicted_qvel'])
    checks['kinematic_worldrate_frames']=bool(np.isfinite(actual_errors).all() and np.isfinite(pred_errors).all() and max(np.max(actual_errors),np.max(pred_errors))<1e-12)
    signal=derive(predicted,actual,rule['horizon_steps'],definitions['control_dt_s']);key=case+'__'+condition
    reports[key]=summarize(signal,rule,checks,case,condition);reports[key]['robot_mass_kg']=fk.robot_mass;reports[key]['world_rate_transform_max_error']=float(max(np.max(actual_errors),np.max(pred_errors)));reports[key]['named_robot_identity']=identity
    allseries[key]={**signal,'time_s':prediction['time_s'],'node_time_s':prediction['node_time_s'][:,1:]}
 verify_registration(reg)
 for name,value in inputs.items():assert bind(ROOT/name)==value,name
 overall='FAIL' if any(r['status']=='FAIL' for r in reports.values()) else ('INCONCLUSIVE' if any(r['status']=='INCONCLUSIVE' for r in reports.values()) else 'PASS')
 write(out/'report.json',dict(iteration='I-112',scope=reg['scope'],definitions=definitions,conditions=reports,overall_status=overall,physics_steps_in_verifier=0,no_new_Gazebo=True,no_controller_gain_default_change=True,all_registered_inputs_sources_unchanged=True,
  qualification='Independent MuJoCo kinematic reduction only. Recorded future commands are retrospective plant-model inputs; actual future states are evaluation-only. Fixed-plane prediction and original per5ms OWN-state/warmstart reset semantics; no online futurecommand prediction, stability certificate or causal gain diagnosis.'))
 np.savez_compressed(out/'signals.npz',**{key+'__'+name:value for key,signal in allseries.items() for name,value in signal.items()})
 write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(overall_status=overall,conditions={k:r['status'] for k,r in reports.items()},report=str(out/'report.json'))))

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--static-models',action='store_true');p.add_argument('--predictions',type=Path);p.add_argument('--prediction-seal',type=Path);p.add_argument('--output',type=Path);args=p.parse_args()
 if args.register:register()
 elif args.static_models:static_models()
 else:
  try:run(args)
  except BaseException:
   if args.output is not None:
    args.output.mkdir(exist_ok=True,parents=True);write(args.output/'failure.json',dict(traceback=traceback.format_exc(),physics_steps_in_verifier=0))
   raise
