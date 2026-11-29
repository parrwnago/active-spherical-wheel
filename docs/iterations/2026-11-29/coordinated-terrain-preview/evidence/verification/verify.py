"""Independent I111 original application criteria and coordinated-reference audit."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,sys,traceback
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'registered_stage01/registration.json';I109=ROOT/'results/simple_terrain_handoff_20261129';OLD=I109/'verification/verify.py'
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
old=module(OLD,'i111_unchanged_independent_i109_metrics');math=module(HERE/'math_checks.py','i111_independent_frame_math');v=old.v
bind,write=old.bind,old.write

def sources():
 return [Path(__file__),HERE/'definitions.json',HERE/'math_checks.py',HERE/'test_contracts.py',HERE/'compare.py',HERE/'static_model.py',HERE/'static_model_stage03/report.json',BASE/'evaluation/definitions.json',BASE/'protocol/design_scope.json',OLD,old.I108,old.MATH]
def register():
 REG.parent.mkdir(exist_ok=False);ps=sources();inputs=[I109/'campaign/bank_N/precision.npz'];write(REG,dict(iteration='I-111',definitions=json.loads((BASE/'evaluation/definitions.json').read_text()),verification_definitions=json.loads((HERE/'definitions.json').read_text()),sources={str(p.relative_to(ROOT)):bind(p) for p in ps},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},numeric_new_arrays_opened=False))
 for p in ps:q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def collect_checks(p,rows,arm,model_path,defs):
 import mujoco
 tol=defs['tolerances'];checks={}
 def ck(name,a,b,limit):
  a,b=np.asarray(a),np.asarray(b);assert a.shape==b.shape,(name,a.shape,b.shape);finite=np.isfinite(a)&np.isfinite(b);same=np.array_equal(np.isfinite(a),np.isfinite(b));err=float(np.max(abs(a[finite]-b[finite]))) if finite.any() else 0.;item=checks.setdefault(name,dict(max_abs=0.,tolerance=limit,rows=0,passed=True));item['max_abs']=max(item['max_abs'],err);item['rows']+=1;item['passed']=bool(item['passed'] and same and err<=limit)
 def flag(name,condition):
  item=checks.setdefault(name,dict(rows=0,passed=True));item['rows']+=1;item['passed']=bool(item['passed'] and condition)
 model=mujoco.MjModel.from_xml_path(str(model_path));data=mujoco.MjData(model);fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork');radius=.1
 config=json.loads((model_path.parent/'model_config.json').read_text());radius=float(config['geometry']['sphere_radius_m']);lean_factor=float(model.body_subtreemass[fork])*radius/(float(model.body_mass[fork])*float(model.body_ipos[fork,2]));anchor_equilibrium=v.rotations(np.asarray(rows[0]['raw_native_reference_quat'])[None,:])[0]
 def bank_normal(x):
  if x<=.25 or x>=.95:w=0.
  elif x<.45:r=(x-.25)/.20;w=r**3*(10-15*r+6*r*r)
  elif x<=.75:w=1.
  else:r=(x-.75)/.20;w=1-r**3*(10-15*r+6*r*r)
  n=np.array([0.,-np.tan(np.deg2rad(6))*w,1.]);return n/np.linalg.norm(n)
 def forbidden(*args,**kwargs):raise AssertionError('Independent verification attempted dynamics')
 with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
  for i,row in enumerate(rows):
   ck('sidecar_time',row['time_s'],p['time_s'][i],1e-8);ck('used_quat_top_vs_precision',row['used_reference_quat'],p['exact_reference_quat'][i],tol['recorded_identity']);ck('used_qpos_top_vs_precision',row['used_reference_qpos'],p['exact_reference_qpos'][i],tol['recorded_identity']);ck('used_feedback_qvel_top',row['feedback_reference_qvel'],p['exact_feedback_reference_qvel'][i],tol['recorded_identity'])
   ck('LQR_used_error_gain',-p['exact_feedback_gain'][i]@p['exact_error'][i],p['exact_lqr_command'][i],tol['recorded_identity'])
   if arm=='N':continue
   f=row['feature'];g=f['reference_generator'];allocation=f['allocation'];flag('declared_information_boundary',row['declared_information_boundary_verified']);flag('allocation_solver_success',allocation['solver_success']);flag('numerical_flag_consistency',f['coordination_numerical_valid']==allocation['solver_success']);flag('declared_ideal_query_count',f['ideal_pair_queries_this_command']==int(arm=='P'));ck('feature_used_quat',f['used_reference_quat'],p['exact_reference_quat'][i],tol['recorded_identity']);ck('feature_used_qpos',f['used_reference_qpos'],p['exact_reference_qpos'][i],tol['recorded_identity']);ck('native_gain_preserved',f['native_gain'],p['exact_feedback_gain'][i],tol['recorded_identity']);ck('current_holding_normal',f['holding_normal'],p['exact_estimated_normal'][i],tol['recorded_identity']);ck('holding_command',f['holding_command'],p['exact_support_command'][i],tol['recorded_identity'])
   data.qpos[:]=p['exact_qpos'][i];data.qvel[:]=p['exact_qvel'][i];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);actual=data.xmat[fork].reshape(3,3);eq=np.asarray(g['equilibrium_rotation']);theta=np.asarray(g['theta_rad']);rate=np.asarray(g['theta_dot_rad_s']);result=math.minimal_up_rate(theta,rate,eq,actual)
   for key,expected in [('omega_equilibrium_raw',result['raw_equilibrium']),('omega_equilibrium_minimal',result['minimal_equilibrium']),('omega_world',result['world']),('omega_body',result['body'])]:ck(key,g[key],expected,tol['world_body_rate_rad_s'])
   ck('up_velocity_identity',np.cross(np.asarray(g['omega_world']),np.asarray(g['desired_up_world'])),result['up_dot_world'],tol['reference_up_derivative']);ck('up_reference',g['desired_up_world'],result['up_world'],tol['rotation_matrix']);ck('actual_body_rate_to_feedback',g['omega_body'],p['exact_feedback_reference_qvel'][i,3:6],tol['recorded_identity'])
   Rraw=v.rotations(np.asarray(row['raw_native_reference_quat'])[None,:])[0];expected_eq=Rraw@math.rotation_vector(np.r_[g['native_theta_rad'],0.]).T;ck('equilibrium_from_raw_current',eq,expected_eq,tol['rotation_matrix']);ck('equilibrium_anchor_constant',eq,anchor_equilibrium,tol['rotation_matrix']);ck('actual_body_rotation',g['actual_body_rotation'],actual,tol['rotation_matrix']);Rused=v.rotations(p['exact_reference_quat'][i:i+1])[0];ck('used_attitude_from_generator',Rused,eq@math.rotation_vector(np.r_[theta,0.]),tol['rotation_matrix'])
   flag('theta_rate_bound',np.linalg.norm(rate)<=np.deg2rad(15)+1e-10);flag('theta_disk_bound',np.linalg.norm(theta)<=np.deg2rad(28)+1e-10);flag('map_contrast_bound',np.linalg.norm(g['map_contrast_rad'])<=np.deg2rad(2)+1e-10)
   if arm=='C':ck('C_zero_map_contrast',g['map_contrast_rad'],np.zeros(2),tol['recorded_identity']);flag('C_no_map_pair',g['map_pair'] is None)
   else:
    pair=g['map_pair'];flag('P_has_map_pair',pair is not None);current=old.reference(float(p['time_s'][i]),{'start_s':1.,'moving_end_s':22.5})[0];future=old.reference(float(p['time_s'][i]+.5),{'start_s':1.,'moving_end_s':22.5})[0];ck('P_nominal_current_station',pair['current_xy'],current,tol['recorded_identity']);ck('P_nominal_future_station',pair['future_xy'],future,tol['recorded_identity']);n0,n1=bank_normal(current[0]),bank_normal(future[0]);ck('P_current_analytic_bank_normal',pair['current_normal'],n0,tol['rotation_matrix']);ck('P_future_analytic_bank_normal',pair['future_normal'],n1,tol['rotation_matrix']);a0=np.arcsin(np.clip(-lean_factor*n0[1],-np.sin(np.deg2rad(28)),np.sin(np.deg2rad(28))));a1=np.arcsin(np.clip(-lean_factor*n1[1],-np.sin(np.deg2rad(28)),np.sin(np.deg2rad(28))));contrast_raw=np.array([-a1+a0,0.]);contrast=contrast_raw*min(1.,np.deg2rad(2)/max(np.linalg.norm(contrast_raw),1e-30));ck('P_map_tilt_difference_raw',g['map_contrast_raw_rad'],contrast_raw,tol['rotation_matrix']);ck('P_map_tilt_difference_bounded',g['map_contrast_rad'],contrast,tol['rotation_matrix'])
   target=np.asarray(f['used_reference_qpos']).copy();quat=p['exact_qpos'][i,3:7];yaw=np.arctan2(2*(quat[0]*quat[3]+quat[1]*quat[2]),1-2*(quat[2]**2+quat[3]**2));outquat=np.empty(4);mujoco.mju_mulQuat(outquat,target[3:7],np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)]));target[3:7]=outquat;target[2]=p['exact_qpos'][i,2];error=np.empty(18);mujoco.mj_differentiatePos(model,error[:9],1.,target,p['exact_qpos'][i]);error[9:]=p['exact_qvel'][i]-p['exact_feedback_reference_qvel'][i];heading=np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]]);error[:2]=heading@error[:2];error[9:11]=heading@error[9:11];error[6:9]=(error[6:9]+np.pi)%(2*np.pi)-np.pi;error[7:9]=0.;error[6]=error[0]/radius-error[4];ck('independent_used_feedback_error',error,p['exact_error'][i],tol['recorded_identity'])
   records=f['current_inferred_records'];mats=[];rots=[]
   for record in records:
    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,record['body_name']);geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,record['geom_name']);flag('record_body_id_name',body==int(record['body']));flag('record_geom_id_name',geom==int(record['geom']));point=np.asarray(record['pos'],float);J=np.zeros((3,model.nv));mujoco.mj_jac(model,data,J,None,point,body);M=np.zeros((2,5));M[:,:3]=J[:2,6:9]
    if record['name'].startswith('belt_'):
     axis=data.geom_xmat[geom].reshape(3,3)[:,1];M[:,3+int(record['name'].startswith('belt_B'))]=axis[:2];ck('belt_axis_world',record['belt_axis_world'],axis,tol['point_jacobian'])
    mats.append(M);rots.append(J[:2,3:6])
   if len(mats):
    M=np.vstack(mats);B=np.asarray(rots);omega=np.asarray(g['omega_body']);rot=np.einsum('nij,j->ni',B,omega);rhs=(-np.tile(np.asarray(allocation['velocity_xy']),(len(mats),1))-rot).ravel();ck('MJC_rolling_matrix',allocation['matrix'],M,tol['point_jacobian']);ck('MJC_body_rotation_jacobian',allocation['body_rotation_jacobian'],B,tol['point_jacobian']);ck('omega_cross_r_rolling_rhs',allocation['rhs'],rhs,tol['point_jacobian']);drive=np.asarray(allocation['drive']);res=(M@drive-rhs).reshape(-1,2);ck('rolling_residual',allocation['residual_xy'],res,tol['point_jacobian']);ck('used_drive_velocity_reference',drive[:3],p['exact_feedback_reference_qvel'][i,6:9],tol['recorded_identity']);ck('used_drive_belt_FF',drive[3:],p['exact_rolling_feedforward'][i,3:],tol['recorded_identity'])
    if allocation['bounded_fallback']:
     opt=math.allocation_optimality(M,rhs,drive,np.asarray(allocation['preference_scale']),np.asarray(allocation['bounds']),tol['allocation_KKT']);flag('bounded_allocation_KKT',opt['passed'])
    else:
     scaled=M*np.asarray(allocation['preference_scale']);U,S,Vt=np.linalg.svd(scaled,full_matrices=False);keep=S>1e-7*(S[0] if len(S) else 0);normalized=Vt[keep].T@((U[:,keep].T@rhs)/S[keep]);expected=normalized*np.asarray(allocation['preference_scale']);ck('unbounded_minimum_preference_solution',drive,expected,1e-8)
   ck('vertical_vref_current_normal',p['exact_feedback_reference_qvel'][i,2],-np.asarray(f['holding_normal'])[:2]@p['exact_feedback_reference_qvel'][i,:2]/max(np.asarray(f['holding_normal'])[2],.2),tol['recorded_identity'])
 flag('original_native_output_policy_flag',np.all(p['original_native_output_policy_unchanged']==(arm=='N')));flag('native_feedback_flag',np.all(p['native_feedback_boundary_verified']==(arm=='N')));flag('old_terrain_blanket_flag',np.all(p['no_truth_or_terrain_read_during_command']==(arm!='P')))
 raw=sum(p['exact_'+name] for name in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta']);ck('component_command_ledger',raw,p['exact_requested'],tol['recorded_identity']);flag('direct_requested_clip_applied',np.array_equal(np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']),p['exact_applied']));flag('actual_previous_input',np.array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1]))
 return dict(checks=checks,passed=all(q['passed'] for q in checks.values()),scope=defs['scope'])

def run(a):
 reg=json.loads(REG.read_text());d=reg['definitions'];vd=reg['verification_definitions']
 for group in ['sources','inputs']:
  for name,value in reg[group].items():assert bind(ROOT/name)==value,name
 out=a.output.resolve();out.mkdir(exist_ok=False);files={}
 for arm in ['N','C','P']:
  outer=a.campaign.resolve()/('bank_'+arm);model=outer/'workspace/mirror/model_offroad.xml';assert model.exists();files[arm]=dict(precision=outer/'precision.npz',summary=outer/'summary.json',features=outer/'feature_rows.jsonl',substeps=outer/'substeps.npz',model=model,config=model.parent/'model_config.json')
 write(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for group in files.values() for p in group.values()}))
 try:
  raw={arm:v.load(ps['precision']) for arm,ps in files.items()};rows={arm:[json.loads(x) for x in ps['features'].read_text().splitlines()] for arm,ps in files.items()};n=raw['N'];original=v.load(I109/'campaign/bank_N/precision.npz');native_fields={key:v.exact(original[key],n[key]) for key in original};assert len(original)==len(n)==50 and all(native_fields.values());reports={};signals={};initial={}
  for arm,p in raw.items():
   t=p['time_s'];assert len(t)>1 and abs(t[0])<1e-8 and t[-1]<=32.5+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8);assert np.array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1);expected=np.asarray([old.reference(float(clock),d) for clock in t]);np.testing.assert_allclose(p['exact_reference_xy'],expected[:,0],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_velocity_m_s'],expected[:,1],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_acceleration_m_s2'],expected[:,2],atol=1e-10,rtol=0)
   initial[arm]={key:v.exact(p[key][:1],n[key][:1]) for key in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']};assert all(initial[arm].values())
   s=old.series(p,n,d);summary=json.loads(files[arm]['summary'].read_text());r=old.summarize(p,s,summary,d);rp=dict(p,exact_reference_quat=np.asarray([row['raw_native_reference_quat'] for row in rows[arm]]));rs=old.series(rp,n,d);rr=old.summarize(rp,rs,summary,d);s['raw_current_native_up_error_deg']=rs['native_up_error_deg'];r['raw_current_native_target_view']=dict(performance_checks=rr['performance_checks'],performance_passed=rr['performance_passed'],windows={name:value['native_up_error_deg'] for name,value in rr['windows'].items()});r['reference_policy_integrity']=collect_checks(p,rows[arm],arm,files[arm]['model'],vd)
   sub=v.load(files[arm]['substeps']);ids=np.rint(sub['control_start_time_s']/.005).astype(int);assert v.exact(sub['held_input'],p['exact_applied'][ids]) and np.all(sub['hold_completed']);r['actual_substep_input_chain_verified']=True;r['contact_assignment']=old.contacts(p);r['spatial']=old.spatial(p,d);r['contact_forces']=old.forces(sub,d);reports['bank_'+arm]=r;signals['bank_'+arm]=s
  contrast=np.asarray([row['feature']['reference_generator']['map_contrast_rad'] for row in rows['P']]);ids=np.flatnonzero(np.any(contrast!=0,axis=1));first=int(ids[0]) if len(ids) else min(len(raw['C']['time_s']),len(raw['P']['time_s']));exclude=['no_truth_or_terrain_read_during_command'];common=min(first,len(raw['C']['time_s']),len(raw['P']['time_s']));prefix={}
  for key in raw['C']:
   if key in exclude:continue
   count=common-1 if key=='command_held_after_row' and len(raw['C']['time_s'])!=len(raw['P']['time_s']) and common==min(len(raw['C']['time_s']),len(raw['P']['time_s'])) else common
   prefix[key]=v.exact(raw['C'][key][:count],raw['P'][key][:count])
  available=bool(first<len(raw['C']['time_s']) and first<len(raw['P']['time_s']));at_first={key:bool(available and v.exact(raw['C'][key][first:first+1],raw['P'][key][first:first+1])) for key in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized']};prefixvalid=bool(all(prefix.values()) and (not len(ids) or not available or all(at_first.values())))
  write(out/'report.json',dict(iteration='I-111',cases=reports,native_I109_all50_exact=native_fields,initial_physical_observer_prior_equal=initial,C_P_preview_only_prefix=dict(preview_never_activated=not bool(len(ids)),first_nonzero_map_contrast_s=None if not len(ids) else float(raw['P']['time_s'][first]),compared_prefix_rows=common,coverage_to_first_contrast=common==first,state_at_contrast_available=available,coverage_censored=bool(common<first or (len(ids) and not available)),held_mask_qualification='Only unmatched shorter terminal held-mask row excluded; all physical/control arrays otherwise exact over available prefix.',excluded_metadata=exclude,fields=prefix,state_at_first_contrast=at_first,passed=prefixvalid),all_reference_policy_integrity_pass=all(r['reference_policy_integrity']['passed'] for r in reports.values()) and prefixvalid,no_automatic_adoption=True))
  np.savez_compressed(out/'signals.npz',**{job+'__'+key:value for job,s in signals.items() for key,value in s.items()});write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(cases={job:dict(absolute_pass=r['performance_passed'],reference_integrity=r['reference_policy_integrity']['passed']) for job,r in reports.items()})))
 except BaseException:write(out/'failure.json',dict(traceback=traceback.format_exc(),physics_episodes=0));raise
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
