"""I110 independent kinematic/normal/force/timing checks; no dynamics replay."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,xml.etree.ElementTree as ET
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;SCOPE=BASE/'protocol/scope.json';DEFS=HERE/'definitions.json';OLD=ROOT/'results/simple_terrain_handoff_20261129';REG=HERE/'registered_stage01/registration.json'

def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def write(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def arrays(p):
 with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def stats(x):
 x=np.asarray(x,float);x=x[np.isfinite(x)]
 return dict(count=len(x),mean=float(x.mean()),rms=float(np.sqrt(np.mean(x*x))),max_abs=float(np.max(abs(x)))) if len(x) else dict(count=0,mean=None,rms=None,max_abs=None)
def rotation(q):
 q=np.asarray(q,float);q=q/np.linalg.norm(q);R=np.zeros(9);mujoco.mju_quat2Mat(R,q);return R.reshape(3,3)
def state_qv(state):
 q=np.r_[state[2:9],state[15:18]];q[3:7]/=np.linalg.norm(q[3:7]);v=np.r_[state[9:12],rotation(q[3:7]).T@state[12:15],state[18:21]];return q,v
def angle(a,b):
 a=np.asarray(a,float);b=np.asarray(b,float);na=np.linalg.norm(a,axis=-1);nb=np.linalg.norm(b,axis=-1);good=(na>1e-12)&(nb>1e-12);out=np.full(na.shape,np.nan);u=np.divide(a,na[...,None],out=np.zeros_like(a),where=na[...,None]>1e-12);v=np.divide(b,nb[...,None],out=np.zeros_like(b),where=nb[...,None]>1e-12);dots=np.sum(u*v,axis=-1);out[good]=np.degrees(np.arccos(np.clip(dots[good],-1,1)));return out

def force_reduce(s):
 rows=s['contact_rows'];n=len(s['time_s']);step=np.repeat(np.arange(n),np.diff(s['contact_offsets']));normal=rows[:,4:7];norm=np.linalg.norm(normal,axis=1);unit=np.divide(normal,norm[:,None],out=np.zeros_like(normal),where=norm[:,None]>1e-12);F=rows[:,7:10];fn=np.einsum('ij,ij->i',unit,F);adm=rows[:,12]>=.5;native=adm&((rows[:,10]>0)|(fn>0));positive=adm&(fn>1e-9);vectors={name:np.zeros((n,3)) for name in ['all','admitted','native','pressure_normal_sum']}
 for name,mask in [('all',np.ones(len(rows),bool)),('admitted',adm),('native',native)]:np.add.at(vectors[name],step[mask],F[mask])
 np.add.at(vectors['pressure_normal_sum'],step[positive],unit[positive]*fn[positive,None]);pressure=np.zeros(n);np.add.at(pressure,step[positive],fn[positive]);vectors['pressure_N']=pressure
 diagnostics=dict(normal_unit_max_error=float(np.max(abs(norm-1))) if len(norm) else 0.,zero_normal_nonzero_tangent_rows=int(np.count_nonzero(adm&(abs(fn)<=1e-9)&(np.linalg.norm(F-fn[:,None]*unit,axis=1)>1e-9))),raw_contact_rows=len(rows),admitted_rows=int(adm.sum()),rejected_rows=int((~adm).sum()))
 return vectors,diagnostics

def model_dependencies(path):
 root=ET.parse(path).getroot();compiler=root.find('compiler');meshdir='' if compiler is None else compiler.get('meshdir','');out=[]
 for mesh in root.findall('./asset/mesh'):
  f=Path(mesh.get('file'));p=f if f.is_absolute() else path.parent/meshdir/f;assert p.exists(),p;out.append(p.resolve())
 return out

def register():
 REG.parent.mkdir(parents=True,exist_ok=False);scope=json.loads(SCOPE.read_text());d=json.loads(DEFS.read_text());inputs={SCOPE:bind(SCOPE),OLD/'campaign/outputs_sealed.json':bind(OLD/'campaign/outputs_sealed.json')};case_paths={}
 for case in d['cases']:
  p=OLD/'campaign'/case;model=p/'workspace/gazebo/mirror/model.xml';case_paths[case]=dict(precision=p/'precision.npz',substeps=p/'substeps.npz',model=model)
  for f in [*case_paths[case].values(),p/'runtime_before_physics.json',p/'ground_verification_before_episode.json',p/'outcome.json',*model_dependencies(model)]:inputs[f]=bind(f)
 for name,expected in scope['bound_inputs'].items():
  p=ROOT/name
  if p in inputs:assert inputs[p]==expected,name
 files=[Path(__file__),DEFS,HERE/'test_contracts.py',ROOT/'results/causal_replay_20261126/substep_trace.py'];write(REG,dict(iteration='I-110',utc=datetime.now(timezone.utc).isoformat(),scope=bind(SCOPE),definitions=d,source={str(p.relative_to(ROOT)):bind(p) for p in files},inputs={str(p.relative_to(ROOT)):v for p,v in inputs.items()},case_paths={c:{k:str(p.relative_to(ROOT)) for k,p in v.items()} for c,v in case_paths.items()},new_own_numeric_arrays_opened=False,method='Independent MuJoCo kinematics, signedforce/normal reduction, directtiming/command checks. Existing I109 outcomes known; ownreductionregisteredbeforearrays.'))
 for p in files:q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)

def ledger_checks(p):
 lqr=-np.einsum('nij,nj->ni',p['exact_feedback_gain'],p['exact_error']);requested=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta']);lqr_error=float(np.max(abs(lqr-p['exact_lqr_command'])));command_error=float(np.max(abs(requested-p['exact_requested'])));assert max(lqr_error,command_error)<1e-11;np.testing.assert_array_equal(np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']),p['exact_applied'])
 return lqr_error,command_error

def case_reduce(p,s,model_path,d):
 n=d['expected_holds'];assert len(p['time_s'])==n+1 and len(s['time_s'])==5*n;assert np.all(s['hold_completed']);assert np.array_equal(s['hold_index'],np.repeat(np.arange(n),5));assert np.array_equal(s['substep_index'],np.tile(np.arange(1,6),n));np.testing.assert_allclose(s['time_s'],np.arange(1,5*n+1)*.001,atol=1e-8,rtol=0);np.testing.assert_array_equal(s['held_input'],p['exact_applied'][s['hold_index']]);np.testing.assert_array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);np.testing.assert_array_equal(s['bridge_state_before'][1:],s['bridge_state'][:-1]);assert np.all(p['native_observer_update_count']==1) and np.all(p['native_feedback_boundary_verified']) and np.all(p['no_truth_or_terrain_read_during_command'])
 lqr_error,command_error=ledger_checks(p)
 model=mujoco.MjModel.from_xml_path(str(model_path));data=mujoco.MjData(model);fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork');mass=float(model.body_subtreemass[fork]);assert mass>0 and abs(mass-model.body_mass.sum())<1e-12;assert not np.any(model.dof_damping[:6]) and not np.any(model.dof_frictionloss[:6]) and not np.any(model.body_gravcomp);assert model.opt.viscosity==0 and model.opt.density==0
 controls=np.vstack([s['bridge_state_before'][:1],s['bridge_state'][4::5]]);com_position=[];com_velocity=[];root_velocity=[];qerr=[];verr=[]
 for i,state in enumerate(controls):
  q,v=state_qv(state);data.qpos[:]=q;data.qvel[:]=v;mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_comVel(model,data);mujoco.mj_subtreeVel(model,data);com_position.append(data.subtree_com[fork].copy());com_velocity.append(data.subtree_linvel[fork].copy());root_velocity.append(state[9:12].copy());qerr.append(float(np.max(abs(q-p['exact_qpos'][i]))));verr.append(float(np.max(abs(v-p['exact_qvel'][i]))))
 com_position=np.asarray(com_position);com_velocity=np.asarray(com_velocity);root_velocity=np.asarray(root_velocity);assert max(qerr)<1e-12 and max(verr)<1e-12;force,fd=force_reduce(s);F={k:force[k].reshape(n,5,3).mean(axis=1) for k in ['all','admitted','native','pressure_normal_sum']};disturbance=s['disturbance_world'][:,:3].reshape(n,5,3).mean(axis=1);required=mass*np.diff(com_velocity,axis=0)/.005;hold_time=p['time_s'][1:];gravity=mass*model.opt.gravity;result=dict(time_s=p['time_s'],hold_end_s=hold_time,hold_start_s=p['time_s'][:-1],COM_position=com_position,COM_velocity=com_velocity,root_velocity=root_velocity,root_minus_COM_velocity=root_velocity-com_velocity,COM_required_force=required,force_all_mean=F['all'],force_admitted_mean=F['admitted'],force_native_mean=F['native'],force_pressure_normal_mean=F['pressure_normal_sum'],force_pressure_normal_last=force['pressure_normal_sum'][4::5],observer_interval_mean_force=p['exact_observer_interval_mean'][1:,:3])
 for name in ['all','admitted','native']:
  result['residual_'+name]=required-(F[name]+gravity+disturbance)
 bodyup=np.array([rotation(q[3:7])[:,2] for q in p['exact_qpos']]);targetup=np.array([rotation(q)[:,2] for q in p['exact_reference_quat']]);estimated=p['exact_estimated_normal'];result.update(body_up=bodyup,target_up=targetup,estimated_normal=estimated,normal_estimated_to_pressure_mean_deg=angle(estimated[1:],F['pressure_normal_sum']),normal_estimated_to_pressure_last_deg=angle(estimated[1:],force['pressure_normal_sum'][4::5]),body_to_target_deg=angle(bodyup,targetup),target_to_estimated_normal_deg=angle(targetup,estimated),body_to_estimated_normal_deg=angle(bodyup,estimated))
 summaries={}
 for name,(lo,hi) in d['windows_s'].items():
  mask=(p['time_s'][:-1]>=lo-1e-8)&(hold_time<=hi+1e-8);current=(p['time_s']>=lo-1e-8)&(p['time_s']<=hi+1e-8);summaries[name]=dict(holds=int(mask.sum()),residual_all_norm_N=stats(np.linalg.norm(result['residual_all'][mask],axis=1)),residual_admitted_norm_N=stats(np.linalg.norm(result['residual_admitted'][mask],axis=1)),residual_native_norm_N=stats(np.linalg.norm(result['residual_native'][mask],axis=1)),observer_interval_force_discrepancy_norm_N=stats(np.linalg.norm(F['all'][mask]-result['observer_interval_mean_force'][mask],axis=1)),estimated_normal_to_pressure_mean_deg=stats(result['normal_estimated_to_pressure_mean_deg'][mask]),estimated_normal_to_pressure_last_deg=stats(result['normal_estimated_to_pressure_last_deg'][mask]),body_to_target_deg=stats(result['body_to_target_deg'][current]),target_to_estimated_normal_deg=stats(result['target_to_estimated_normal_deg'][current]),root_minus_COM_velocity_norm_m_s=stats(np.linalg.norm(result['root_minus_COM_velocity'][current],axis=1)))
 return result,dict(rows=n+1,substeps=5*n,holds=n,mass_kg=mass,gravity_m_s2=model.opt.gravity,qpos_endpoint_max_abs=max(qerr),qvel_endpoint_max_abs=max(verr),lqr_ledger_max_abs=lqr_error,requested_ledger_max_abs=command_error,force_row_diagnostics=fd,windows=summaries,timing_input_chain_verified=True,source_model=str(model_path.relative_to(ROOT)))

def run(a):
 reg=json.loads(REG.read_text());assert reg['scope']==bind(SCOPE)
 for path,value in {**reg['source'],**reg['inputs']}.items():assert bind(ROOT/path)==value,path
 out=a.output.resolve();out.mkdir(exist_ok=False);write(out/'registered_before_arrays.json',dict(registration=bind(REG),source=reg['source'],inputs=reg['inputs'],definitions=reg['definitions']));reports={};allseries={}
 # These functions are never needed for kinematics; trap any accidental replay.
 from unittest.mock import patch
 with patch.object(mujoco,'mj_step',side_effect=AssertionError('No physics replay')),patch.object(mujoco,'mj_step1',side_effect=AssertionError('No physics replay')),patch.object(mujoco,'mj_step2',side_effect=AssertionError('No physics replay')):
  for case,paths in reg['case_paths'].items():
   p=arrays(ROOT/paths['precision']);s=arrays(ROOT/paths['substeps']);series,report=case_reduce(p,s,ROOT/paths['model'],reg['definitions']);reports[case]=report;allseries[case]=series
 write(out/'report.json',dict(iteration='I-110 independent',definitions=reg['definitions'],cases=reports,no_new_physics=True,comparison_scope='Independent5msCOM/force/normal/timing/commandchecks, notnewacceptanceorfullprimaryreplication.'));np.savez_compressed(out/'series.npz',**{case+'__'+k:v for case,s in allseries.items() for k,v in s.items()});write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean(reports)))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
