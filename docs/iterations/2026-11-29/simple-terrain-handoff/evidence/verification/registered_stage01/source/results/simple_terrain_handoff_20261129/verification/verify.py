"""Independent I109 geometry, direct arithmetic, force reduction and declared policy.
No primary scorer/controller/feature implementation import; reuse older independent I108 policy audit.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;DEFS=BASE/'evaluation/definitions.json';SETTINGS=BASE/'feature/settings.json';I108=ROOT/'results/belt_handoff_continuity_20261129/verification/verify.py';MATH=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py'
spec=importlib.util.spec_from_file_location('i109_older_independent_policy',I108);old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old);v=old.v
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2','abs_signed_cross_m','abs_signed_along_clock_m']
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,x):
 with Path(p).open('x') as f:json.dump(v.clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def register():
 out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False);files=[Path(__file__),DEFS,SETTINGS,I108,MATH,HERE/'compare.py',HERE/'test_contracts.py',BASE/'fixture/settings.json',BASE/'fixture/terrain_route.py']
 write(out/'registration.json',dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):bind(p) for p in files},definitions=json.loads(DEFS.read_text()),settings=json.loads(SETTINGS.read_text()),new_arrays_opened=False,scope='Independentpiecewisetime law, finite-segmentgeometry, sampledforceandcontactassignmentarithmetic, actualinputchain and previouslyregisteredindependentI108policy. No primary/controller/featureimport.'))
 for p in files:
  target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def reference(t,d):
 elapsed=min(max(t-d['start_s'],0),d['moving_end_s']-d['start_s']);T=d['moving_end_s']-d['start_s'];ramp=1.5;speed=1.2/(T-ramp)
 if elapsed<ramp:
  r=elapsed/ramp;position=speed*ramp*(r**3-.5*r**4);velocity=speed*r*r*(3-2*r);acceleration=6*speed*r*(1-r)/ramp
 elif elapsed<=T-ramp:position=speed*(elapsed-ramp/2);velocity=speed;acceleration=0.
 else:
  r=(T-elapsed)/ramp;position=1.2-speed*ramp*(r**3-.5*r**4);velocity=speed*r*r*(3-2*r);acceleration=-6*speed*r*(1-r)/ramp
 return np.array([[position,0.],[velocity,0.],[acceleration,0.]])
def series(p,n,d):
 q=p['exact_qpos'];vel=p['exact_qvel'];t=p['time_s'];R=v.rotations(q[:,3:7]);up=R[:,:,2];own=v.rotations(p['exact_reference_quat'])[:,:,2];point=q[:,:2];line=np.array([d['start_xy_m'],d['goal_xy_m']]);acc=np.full(len(t),np.nan)
 if len(t)>10:acc[10:]=np.linalg.norm(vel[10:,:3]-vel[:-10,:3],axis=1)/.05
 saved=np.full(len(t),np.nan);count=min(len(t),len(n['time_s']));assert v.exact(t[:count],n['time_s'][:count]);saved[:count]=v.angle(up[:count],v.rotations(n['exact_reference_quat'][:count])[:,:,2]);omega=np.einsum('nij,nj->ni',R,vel[:,3:6]);cross=point[:,1]-d['start_xy_m'][1];along=point[:,0]-p['exact_reference_xy'][:,0]
 return dict(time_s=t,timed_error_m=np.linalg.norm(point-p['exact_reference_xy'],axis=1),geometric_error_m=v.polyline(point,line),goal_distance_m=np.linalg.norm(point-line[-1],axis=1),xy_speed_m_s=np.linalg.norm(vel[:,:2],axis=1),timed_velocity_residual_m_s=np.linalg.norm(vel[:,:2]-p['exact_reference_velocity_m_s'],axis=1),native_up_error_deg=v.angle(up,own),saved_N_up_error_deg=saved,absolute_tilt_deg=v.angle(up,np.tile([0.,0.,1.],(len(t),1))),total_angular_speed_rad_s=np.linalg.norm(vel[:,3:6],axis=1),world_z_speed_abs_rad_s=abs(omega[:,2]),acceleration_50ms_3d_m_s2=acc,signed_cross_m=cross,signed_along_clock_m=along,abs_signed_cross_m=abs(cross),abs_signed_along_clock_m=abs(along))
def summarize(p,s,summary,d):
 t=p['time_s'];coverage={};windows={}
 for name,(lo,hi) in d['windows_s'].items():
  mask=v.mask(t,lo,hi);coverage[name]=dict(complete=bool(t[0]<=lo+1e-8 and t[-1]>=hi-1e-8),samples=int(mask.sum()),observed_end_s=float(min(hi,t[-1])) if t[-1]>=lo-1e-8 else None);windows[name]={}
  for key in KEYS:
   good=mask.copy()
   if key.startswith('acceleration'):good[:10]=False;good[10:]&=mask[:-10]
   windows[name][key]=v.stats(t,s[key],good)
 moving=v.mask(t,d['start_s'],d['moving_end_s'],False);whole=v.mask(t,0,d['end_s']);tail=v.mask(t,d['final_start_s'],d['end_s']);completecoverage=coverage['whole']['complete'] and len(t)==d['expected_complete_rows'];tailcoverage=coverage['final']['complete'] and int(tail.sum())==401;checks=[]
 complete=bool(summary.get('completed') and summary.get('failure') is None and completecoverage);checks.append(dict(name='complete_no_physical_failure',actual=complete,limit=True,passed=complete))
 mapping={'moving_geometric_rms_m':('geometric_error_m',moving,'rms'),'moving_geometric_peak_m':('geometric_error_m',moving,'maximum'),'moving_timed_rms_m':('timed_error_m',moving,'rms'),'full_timed_peak_m':('timed_error_m',whole,'maximum'),'native_up_peak_deg':('native_up_error_deg',whole,'maximum'),'native_up_rms_deg':('native_up_error_deg',whole,'rms'),'absolute_tilt_peak_deg':('absolute_tilt_deg',whole,'maximum'),'planar_speed_peak_m_s':('xy_speed_m_s',whole,'maximum'),'acceleration_50ms_3d_peak_m_s2':('acceleration_50ms_3d_m_s2',whole,'maximum')}
 for key,limit in d['practical_screen'].items():
  signal,mask,stat=mapping[key];a=v.stats(t,s[signal],mask);value=None if a is None else a[stat];checks.append(dict(name=key,actual=value,limit=limit,passed=bool(completecoverage and value is not None and value<=limit+1e-12)))
 cfg=d['settling'];pos=tailcoverage and bool(np.all(s['goal_distance_m'][tail]<=cfg['goal_distance_m']+1e-12) and np.all(s['xy_speed_m_s'][tail]<=cfg['xy_speed_m_s']+1e-12) and np.all(s['native_up_error_deg'][tail]<=cfg['native_up_error_deg']+1e-12) and np.all(s['absolute_tilt_deg'][tail]<=cfg['absolute_tilt_deg']+1e-12));rot=tailcoverage and bool(np.all(s['total_angular_speed_rad_s'][tail]<=cfg['total_angular_speed_rad_s']+1e-12));checks.extend([dict(name='final2s_position_speed_balance',actual=bool(pos),limit=True,passed=bool(pos)),dict(name='final2s_full_platform_rotation',actual=bool(rot),limit=True,passed=bool(rot))]);passed=all(x['passed'] for x in checks)
 return dict(rows=len(t),end_s=float(t[-1]),complete_no_physical_failure=complete,windows=windows,window_coverage=coverage,performance_checks=checks,performance_passed=passed,decision='PASS_DECLARED_SIMPLE_CASE' if passed else 'LIMITATIONS_REMAIN',final_window_censored=not tailcoverage,historical_world_z_final_passed=bool(tailcoverage and np.all(s['world_z_speed_abs_rad_s'][tail]<=cfg['historic_world_z_speed_rad_s']+1e-12)))
def contacts(p):
 truth=np.maximum(p['truth_patch_loads_N'],0);estimate=np.maximum(p['exact_estimated_support_loads_N'],0);a=truth.sum(axis=1);b=estimate.sum(axis=1);valid=(a>.001)&(b>.001);held=p['command_held_after_row'];dt=np.r_[np.diff(p['time_s']),0.];m=valid&held;bad=valid&(truth.argmax(axis=1)!=estimate.argmax(axis=1));presence=(a>.001)!=(b>.001);TV=np.sum(abs(truth/np.maximum(a[:,None],1e-12)-estimate/np.maximum(b[:,None],1e-12)),axis=1)/2;err=np.sqrt(np.sum((p['exact_estimated_contact_point_m']-p['truth_equivalent_point_m'])**2,axis=1));finite=m&np.isfinite(err)
 return dict(dominant_argmax_mismatch_held_s=float(np.sum(dt[held&bad])),support_presence_mismatch_held_s=float(np.sum(dt[held&presence])),dominant_evaluable_held_s=float(np.sum(dt[m])),loadshare_TV_mean=float(TV[m].mean()) if m.any() else None,equivalent_point_error_mm_rms=float(np.sqrt(np.mean(err[finite]**2))*1000) if finite.any() else None)
def spatial(p,d):
 x=p['exact_qpos'][:,0];t=p['time_s'];marks=[]
 for mark in d['markers_x_m']:
  forward=[i for i in range(1,len(x)) if x[i-1]<mark<=x[i]];backward=[i for i in range(1,len(x)) if x[i-1]>=mark>x[i]];i=forward[0] if forward else None;state=None if i is None else dict(recorded_time_s=float(t[i]),shaft_rad=float(p['exact_qpos'][i,7]),actual_support_family=['shell_A_or_rim','shell_B_or_rim','belt_A','belt_B'][int(np.argmax(p['truth_patch_loads_N'][i]))] if sum(p['truth_patch_loads_N'][i])>.001 else 'none',inferred_support_family=['shell_A_or_rim','shell_B_or_rim','belt_A','belt_B'][int(np.argmax(p['exact_estimated_support_loads_N'][i]))] if sum(p['exact_estimated_support_loads_N'][i])>.001 else 'none',truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],new_used_belt_A_B_m_s=p['exact_applied'][i,3:]);marks.append(dict(marker_x_m=mark,first_forward_support_state=state,first_forward_crossing_sample_s=float(t[forward[0]]) if forward else None,forward_crossing_samples_s=t[forward],backward_crossing_samples_s=t[backward],censored=not bool(forward)))
 xy=p['exact_qpos'][:,:2];held=p['command_held_after_row'];dt=np.r_[np.diff(t),0.]
 return dict(wheelcentre_crossings=marks,outside_path_corridor_15cm_held_s=float(dt[held&(abs(xy[:,1])>.15)].sum()),outside_visual_bounds_held_s=float(dt[held&((xy[:,0]<-.3)|(xy[:,0]>1.5)|(abs(xy[:,1])>.4))].sum()),outside_physical_mesh_bounds_held_s=float(dt[held&((xy[:,0]<-.6)|(xy[:,0]>1.8)|(abs(xy[:,1])>.7))].sum()),actual_xy_bounds=[xy.min(axis=0),xy.max(axis=0)])
def forces(sub,d):
 n=len(sub['time_s']);rows=sub['contact_rows'];solve=np.repeat(np.arange(n),np.diff(sub['contact_offsets']));mask=rows[:,12]>=.5;rr=rows[mask];ss=solve[mask];tags=rr[:,0].astype(int);axis=rr[:,4:7]/np.maximum(np.linalg.norm(rr[:,4:7],axis=1)[:,None],1e-12);force=rr[:,7:10];fn=np.einsum('ij,ij->i',force,axis);nf=fn[:,None]*axis;F=np.zeros((n,7,3));N=np.zeros_like(F);np.add.at(F,(ss,tags),force);np.add.at(N,(ss,tags),nf);windows={}
 for key,(lo,hi) in d['windows_s'].items():
  choose=(sub['control_start_time_s']>=lo-1e-8)&(sub['control_start_time_s']<hi-1e-8);windows[key]={}
  for j,name in enumerate(['shell_A','shell_B','belt_A','belt_B','rim_A','rim_B','body']):windows[key][name]=dict(sampled_force_integral_world_Ns=F[choose,j].sum(axis=0)*.001,sampled_normal_integral_world_Ns=N[choose,j].sum(axis=0)*.001,sampled_tangent_integral_world_Ns=(F[choose,j]-N[choose,j]).sum(axis=0)*.001,force_peak_norm_N=float(np.linalg.norm(F[choose,j],axis=1).max()) if choose.any() else None)
 return dict(solves=n,windows=windows,zero_normal_nonzero_tangent_rows=int(np.sum((abs(fn)<=1e-9)&(np.linalg.norm(force-nf,axis=1)>1e-9))))
def audit_policy(p,features,arm,d,settings):
 n=len(p['time_s']);assert len(features)==n;alpha=0.;delta=np.zeros((n,5));actualdelta=np.zeros((n,5));enabled=np.zeros(n,bool);alphas=[];fallback=0;maxclosure=0.
 raw=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
 for i,row in enumerate(features):
  assert abs(row['time_s']-p['time_s'][i])<1e-8;assert row['native_original_boundary_verified'];np.testing.assert_array_equal(row['raw_native_reference_quat'],p['exact_reference_quat'][i]);np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
  if arm=='N':continue
  assert row['candidate_declared_boundary_verified'];f=row['feature'];assert f['control_index']==i;on=i>=settings['enable_control_index'];first=i==settings['enable_control_index'];enabled[i]=on
  assert f['enabled']==on and f['first_enabled_row']==first
  loads=p['exact_estimated_support_loads_N'][i];fraction=float(loads[3]/max(float(sum(loads)),1e-12));weight=float(p['exact_sync_weights'][i,4]);at=float(np.clip(fraction/settings['full_load_fraction'],0,1));step=settings['control_dt_s']/settings['load_transfer_duration_s'];before=alpha
  if not on or first:alpha=0.
  elif at>alpha:alpha=min(at,alpha+step)
  else:alpha=max(at,alpha-step)
  for key,value in [('load_fraction_B',fraction),('preview_weight_B',weight),('alpha_before',before),('alpha_target',at),('alpha_after',alpha),('alpha_step_limit',step)]:np.testing.assert_allclose(f[key],value,atol=1e-12,rtol=0)
  available=f['preview_target_B'] is not None and f['projected_axis_norm_B'] is not None and f['projected_axis_norm_B']**2>=settings['minimum_projected_axis_norm_squared'];eligible=bool(available and (weight>0 or fraction>=settings['full_load_fraction']));assert f['matching_available']==available and f['matching_eligible']==eligible
  if available:
   matching=float(f['preview_target_B']) if eligible else 0.;np.testing.assert_allclose(f['matching_B'],matching,atol=1e-12,rtol=0)
  else:matching=None;assert f['matching_B'] is None;fallback+=on
  native=np.asarray(f['native_applied']);np.testing.assert_allclose(f['native_requested'],raw[i],atol=1e-11,rtol=0);np.testing.assert_array_equal(native,np.clip(f['native_requested'],-p['exact_input_bounds'][i],p['exact_input_bounds'][i]));np.testing.assert_allclose(np.asarray(f['native_requested'])+f['native_clipping'],native,atol=1e-11,rtol=0)
  desired=float(native[4]) if not(on and available) else (1-alpha)*matching+alpha*float(native[4]);prior=float(p['exact_previous_applied'][i,4]);bound=float(p['exact_input_bounds'][i,4]);limit=settings['control_dt_s']*settings['max_surface_speed_slew_m_s2'];lo=max(-bound,prior-limit);hi=min(bound,prior+limit);used=float(np.clip(desired,lo,hi)) if on else float(native[4])
  for key,value in [('desired_B',desired),('previous_applied_B',prior),('native_applied_B',float(native[4])),('slew_step_limit_m_s',limit),('interval_lower_B',lo),('interval_upper_B',hi),('used_B',used)]:np.testing.assert_allclose(f[key],value,atol=1e-12,rtol=0)
  assert f['slew_limited']==bool(on and used!=desired);np.testing.assert_allclose(p['exact_applied'][i,4],used,atol=1e-12,rtol=0)
  np.testing.assert_array_equal(f['previous_applied'],p['exact_previous_applied'][i]);np.testing.assert_array_equal(f['used_requested'],p['exact_requested'][i]);np.testing.assert_array_equal(f['used_applied'],p['exact_applied'][i]);np.testing.assert_array_equal(f['used_clipping'],p['exact_clipping_command_delta'][i]);np.testing.assert_array_equal(np.asarray(f['native_requested'])[:4],p['exact_requested'][i,:4]);np.testing.assert_array_equal(native[:4],p['exact_applied'][i,:4])
  delta[i]=f['handoff_command_delta'];actualdelta[i]=f['actual_input_delta'];assert not np.any(delta[i,:4]) and not np.any(actualdelta[i,:4]);np.testing.assert_allclose(delta[i],p['exact_requested'][i]-f['native_requested'],atol=1e-11,rtol=0);np.testing.assert_allclose(actualdelta[i],p['exact_applied'][i]-native,atol=1e-11,rtol=0)
  if on:assert p['exact_requested'][i,4]==p['exact_applied'][i,4] and p['exact_clipping_command_delta'][i,4]==0.
  if not on:assert v.exact(np.asarray(f['native_requested']),p['exact_requested'][i]) and v.exact(native,p['exact_applied'][i])
  alphas.append(alpha)
 np.testing.assert_allclose(raw+delta,p['exact_requested'],atol=1e-11,rtol=0);np.testing.assert_array_equal(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']));np.testing.assert_allclose(p['exact_requested']+p['exact_clipping_command_delta'],p['exact_applied'],atol=1e-11,rtol=0);np.testing.assert_array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);ids=np.flatnonzero(np.any(actualdelta!=0,axis=1));maximum=enabled_held_step(p['time_s'],p['exact_applied'][:,4],p['exact_previous_applied'][:,4],p['command_held_after_row'],d['enabled_from_s']) if arm=='S' else None
 return dict(enabled_clock_held_B_step_max_m_s=enabled_held_step(p['time_s'],p['exact_applied'][:,4],p['exact_previous_applied'][:,4],p['command_held_after_row'],d['enabled_from_s']),command_closure_max_abs=float(np.max(abs(raw+delta-p['exact_requested']))),native_lqr_ledger_preserved=True,active_held_rows=int(np.sum(enabled&p['command_held_after_row'])),nonzero_applied_delta_rows=len(ids),first_applied_delta_s=float(p['time_s'][ids[0]]) if len(ids) else None,postnative_delta_peak_abs=np.max(abs(delta),axis=0),actual_input_delta_peak_abs=np.max(abs(actualdelta),axis=0),max_enabled_held_B_step_m_s=maximum,B_slew_bound_passed=bool(maximum is None or maximum<=d['B_step_limit_m_s']+1e-12),fallback_rows=int(fallback),alpha_range=[float(min(alphas[d['enabled_from_control_index']:])),float(max(alphas[d['enabled_from_control_index']:]))] if arm=='S' else None,all_scope_checks_passed=True)
def run(a):
 regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text());d=reg['definitions'];settings=reg['settings']
 for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);paths={}
 for terrain in d['maps']:
  for variant in d['variants']:
   job=f'{terrain}_{variant}';p=a.campaign.resolve()/job;paths[job]={k:p/name for k,name in dict(precision='precision.npz',summary='summary.json',features='feature_rows.jsonl',substeps='substeps.npz',outcome='outcome.json').items()}
 write(out/'registered_before_arrays.json',dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),registration=bind(regpath),inputs={str(p.relative_to(ROOT)):bind(p) for group in paths.values() for p in group.values()}));raw={job:v.load(p['precision']) for job,p in paths.items()};cases={};initial={};signals={}
 for terrain in d['maps']:
  n,s0=raw[terrain+'_N'],raw[terrain+'_S0'];initial[terrain]={k:v.exact(n[k][:1],s0[k][:1]) for k in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']};assert all(initial[terrain].values())
  for variant in d['variants']:
   job=f'{terrain}_{variant}';p=raw[job];t=p['time_s'];assert len(t)>1 and abs(t[0])<1e-8 and np.all(abs(np.diff(t)-.005)<1e-8) and t[-1]<=32.5+1e-8;np.testing.assert_array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1);ref=np.array([reference(float(x),d) for x in t]);np.testing.assert_allclose(p['exact_reference_xy'],ref[:,0],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_velocity_m_s'],ref[:,1],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_acceleration_m_s2'],ref[:,2],atol=1e-10,rtol=0)
   features=[json.loads(x) for x in paths[job]['features'].read_text().splitlines()];policy=audit_policy(p,features,'N' if variant=='N' else 'S',d,settings);s=series(p,n,d);summary=json.loads(paths[job]['summary'].read_text());report=summarize(p,s,summary,d);report.update(original_native_output_policy_unchanged=variant=='N',native_feedback_input_routing_verified=all(x['native_original_boundary_verified'] for x in features),declared_output_policy_valid=policy['all_scope_checks_passed'],policy_ledger=policy,contact_assignment=contacts(p),spatial=spatial(p,d));sub=v.load(paths[job]['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],p['exact_applied'][ii]);assert np.all(p['native_observer_update_count']==1) and np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['mirror_previous_applied_matches_physical']);report['contact_forces']=forces(sub,d);report['substep_input_chain_verified']=True;cases[job]=report;signals[job]=s
 write(out/'report.json',dict(iteration='I-109',definitions=d,initial_physical_observer_prior_equal=initial,cases=cases,all_six_cases_pass=all(x['performance_passed'] for x in cases.values()),no_old_Mars_parity_claim=True,no_automatic_adoption=True));np.savez_compressed(out/'signals.npz',**{job+'__'+key:value for job,s in signals.items() for key,value in s.items()});write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(v.clean({job:dict(complete=x['complete_no_physical_failure'],passed=x['performance_passed']) for job,x in cases.items()})))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--campaign',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
