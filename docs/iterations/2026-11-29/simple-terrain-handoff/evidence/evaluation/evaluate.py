"""I109 prospective simple-terrain scoring; no old-Mars reference/parity claim."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
DEFS=HERE/'definitions.json';FIXTURE=BASE/'fixture/terrain_route.py'
I108=ROOT/'results/belt_handoff_continuity_20261129/evaluation/evaluate.py';I91=ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py'
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
prior=module(I108,'i109_prior_primary_ledger');core=module(I91,'i109_primary_command_math')
binding,clean,write,arrays,stat=prior.binding,prior.clean,prior.write,prior.arrays,prior.stat
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2','abs_signed_cross_m','abs_signed_along_clock_m']
def exact(x,y):return x.dtype==y.dtype and x.shape==y.shape and x.tobytes()==y.tobytes()
def register():
 out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False)
 files=[Path(__file__),DEFS,FIXTURE,BASE/'feature/settings.json',I108,I91,ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json',ROOT/'src/spherical_wheel/offroad_experiments.py',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
 write(out/'registration.json',dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),definitions=json.loads(DEFS.read_text()),sources={str(p.relative_to(ROOT)):binding(p) for p in files},new_arrays_opened=False,scope='Newsimpleterrains,declarednewpathclock; unchanged12absoluteapplicationthresholds; all6casesincludingpartialfailures,censoredfixedfinalwindow; nooldMarsparity.'))
 for p in files:
  q=out/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def signals(p,native,d):
 t=p['time_s'];q=p['exact_qpos'];v=p['exact_qvel'];R=core.legacy.rotation(q[:,3:7]);up=R[:,:,2];own=core.legacy.rotation(p['exact_reference_quat'])[:,:,2];omega=np.einsum('nij,nj->ni',R,v[:,3:6]);ref=p['exact_reference_xy'];along=q[:,0]-ref[:,0];cross=q[:,1]-d['start_xy_m'][1];clamp=np.clip(q[:,0],d['start_xy_m'][0],d['goal_xy_m'][0]);angle=lambda a,b:np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)));saved=np.full(len(t),np.nan);m=min(len(t),len(native['time_s']));assert np.array_equal(t[:m],native['time_s'][:m]);saved[:m]=angle(up[:m],core.legacy.rotation(native['exact_reference_quat'][:m])[:,:,2]);acc=np.full(len(t),np.nan)
 if len(t)>10:acc[10:]=np.linalg.norm(v[10:,:3]-v[:-10,:3],axis=1)/.05
 return dict(time_s=t,xy=q[:,:2],timed_error_m=np.linalg.norm(q[:,:2]-ref,axis=1),geometric_error_m=np.hypot(q[:,0]-clamp,cross),goal_distance_m=np.linalg.norm(q[:,:2]-d['goal_xy_m'],axis=1),xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),timed_velocity_residual_m_s=np.linalg.norm(v[:,:2]-p['exact_reference_velocity_m_s'],axis=1),native_up_error_deg=angle(up,own),saved_N_up_error_deg=saved,absolute_tilt_deg=angle(up,np.tile([0.,0.,1.],(len(t),1))),total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),world_z_speed_abs_rad_s=abs(omega[:,2]),acceleration_50ms_3d_m_s2=acc,signed_cross_m=cross,signed_along_clock_m=along,abs_signed_cross_m=abs(cross),abs_signed_along_clock_m=abs(along))
def summarize(p,s,summary,d):
 t=p['time_s'];windows={};coverage={}
 for name,(lo,hi) in d['windows_s'].items():
  mask=core.mask(t,lo,hi);coverage[name]=dict(complete=bool(t[0]<=lo+1e-8 and t[-1]>=hi-1e-8),samples=int(mask.sum()),observed_end_s=float(min(hi,t[-1])) if t[-1]>=lo-1e-8 else None);windows[name]={}
  for k in KEYS:
   m=mask.copy()
   if k.startswith('acceleration'):m[:10]=False;m[10:]&=mask[:-10]
   windows[name][k]=stat(t,s[k],m)
 moving=core.mask(t,d['start_s'],d['moving_end_s'],False);full=core.mask(t,0,d['end_s']);tail=core.mask(t,d['final_start_s'],d['end_s']);fullcoverage=coverage['whole']['complete'] and len(t)==d['expected_complete_rows'];tailcoverage=coverage['final']['complete'] and int(tail.sum())==401
 metric=dict(moving_geometric_rms_m=stat(t,s['geometric_error_m'],moving),moving_geometric_peak_m=stat(t,s['geometric_error_m'],moving),moving_timed_rms_m=stat(t,s['timed_error_m'],moving),full_timed_peak_m=stat(t,s['timed_error_m'],full),native_up_peak_deg=stat(t,s['native_up_error_deg'],full),native_up_rms_deg=stat(t,s['native_up_error_deg'],full),absolute_tilt_peak_deg=stat(t,s['absolute_tilt_deg'],full),planar_speed_peak_m_s=stat(t,s['xy_speed_m_s'],full),acceleration_50ms_3d_peak_m_s2=stat(t,s['acceleration_50ms_3d_m_s2'],full));checks=[]
 def add(name,actual,limit,ok):checks.append(dict(name=name,actual=actual,limit=limit,passed=bool(ok)))
 complete=bool(summary.get('completed') and summary.get('failure') is None and fullcoverage);add('complete_no_physical_failure',complete,True,complete)
 for k,limit in d['practical_screen'].items():
  value=None if metric[k] is None else metric[k]['rms' if k.endswith('rms_m') or k.endswith('rms_deg') else 'maximum'];add(k,value,limit,bool(fullcoverage and value is not None and value<=limit+1e-12))
 cfg=d['settling'];good=(s['goal_distance_m']<=cfg['goal_distance_m']+1e-12)&(s['xy_speed_m_s']<=cfg['xy_speed_m_s']+1e-12)&(s['native_up_error_deg']<=cfg['native_up_error_deg']+1e-12)&(s['absolute_tilt_deg']<=cfg['absolute_tilt_deg']+1e-12);pos=bool(tailcoverage and np.all(good[tail]));rot=bool(tailcoverage and np.all(s['total_angular_speed_rad_s'][tail]<=cfg['total_angular_speed_rad_s']+1e-12));add('final2s_position_speed_balance',pos,True,pos);add('final2s_full_platform_rotation',rot,True,rot)
 return dict(rows=len(t),end_s=float(t[-1]),complete_no_physical_failure=complete,windows=windows,window_coverage=coverage,performance_checks=checks,performance_passed=all(x['passed'] for x in checks),decision='PASS_DECLARED_SIMPLE_CASE' if all(x['passed'] for x in checks) else 'LIMITATIONS_REMAIN',final_window_censored=not tailcoverage,historical_world_z_final_passed=bool(tailcoverage and np.all(s['world_z_speed_abs_rad_s'][tail]<=cfg['historic_world_z_speed_rad_s']+1e-12)))
def spatial(p,d):
 t=p['time_s'];x=p['exact_qpos'][:,0];out=[]
 for mark in d['markers_x_m']:
  ids=np.flatnonzero((x[:-1]<mark)&(x[1:]>=mark))+1;back=np.flatnonzero((x[:-1]>=mark)&(x[1:]<mark))+1;i=int(ids[0]) if len(ids) else None;state=None if i is None else dict(recorded_time_s=float(t[i]),shaft_rad=float(p['exact_qpos'][i,7]),actual_support_family=['shell_A_or_rim','shell_B_or_rim','belt_A','belt_B'][int(np.argmax(p['truth_patch_loads_N'][i]))] if sum(p['truth_patch_loads_N'][i])>.001 else 'none',inferred_support_family=['shell_A_or_rim','shell_B_or_rim','belt_A','belt_B'][int(np.argmax(p['exact_estimated_support_loads_N'][i]))] if sum(p['exact_estimated_support_loads_N'][i])>.001 else 'none',truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],new_used_belt_A_B_m_s=p['exact_applied'][i,3:]);out.append(dict(marker_x_m=mark,first_forward_support_state=state,first_forward_crossing_sample_s=float(t[ids[0]]) if len(ids) else None,forward_crossing_samples_s=t[ids],backward_crossing_samples_s=t[back],censored=not bool(len(ids))))
 held=p['command_held_after_row'];dt=np.r_[np.diff(t),0.];xy=p['exact_qpos'][:,:2];outside_corridor=abs(xy[:,1])>.15;outside_visual=(xy[:,0]<-.3)|(xy[:,0]>1.5)|(abs(xy[:,1])>.4);outside_physical=(xy[:,0]<-.6)|(xy[:,0]>1.8)|(abs(xy[:,1])>.7)
 return dict(marker_qualification=d['reference_markers'],wheelcentre_crossings=out,outside_path_corridor_15cm_held_s=float(dt[held&outside_corridor].sum()),outside_visual_bounds_held_s=float(dt[held&outside_visual].sum()),outside_physical_mesh_bounds_held_s=float(dt[held&outside_physical].sum()),actual_xy_bounds=[xy.min(axis=0),xy.max(axis=0)])
def contacts(p):
 truth=np.maximum(p['truth_patch_loads_N'],0);estimate=np.maximum(p['exact_estimated_support_loads_N'],0);ta=truth.sum(axis=1);ea=estimate.sum(axis=1);tv=.5*np.sum(abs(truth/np.maximum(ta[:,None],1e-12)-estimate/np.maximum(ea[:,None],1e-12)),axis=1);both=(ta>.001)&(ea>.001);bad=both&(np.argmax(truth,axis=1)!=np.argmax(estimate,axis=1));presence=(ta>.001)!=(ea>.001);dt=np.r_[np.diff(p['time_s']),0.];held=p['command_held_after_row'];valid=held&both;error=np.linalg.norm(p['exact_estimated_contact_point_m']-p['truth_equivalent_point_m'],axis=1);finite=np.isfinite(error)&valid
 return dict(dominant_argmax_mismatch_held_s=float(dt[held&bad].sum()),support_presence_mismatch_held_s=float(dt[held&presence].sum()),dominant_evaluable_held_s=float(dt[valid].sum()),loadshare_TV_mean=float(np.mean(tv[valid])) if valid.any() else None,equivalent_point_error_mm_rms=float(np.sqrt(np.mean(error[finite]**2))*1000) if finite.any() else None,qualification='Control-state,last-solvepressure only. Argmax can be ambiguous with two rims/multicontact; TV and point metrics separate. Truth never controls robot.')
def force_summary(sub,d):
 n=len(sub['time_s']);names=['shell_A','shell_B','belt_A','belt_B','rim_A','rim_B','body'];F=np.zeros((n,7,3));normal=np.zeros_like(F);zero=np.zeros(n,int)
 for i in range(n):
  rows=sub['contact_rows'][sub['contact_offsets'][i]:sub['contact_offsets'][i+1]]
  for row in rows:
   if row[12]<.5:continue
   tag=int(row[0]);axis=row[4:7]/max(float(np.linalg.norm(row[4:7])),1e-12);f=row[7:10];fn=float(f@axis);nf=fn*axis
   if tag<7:F[i,tag]+=f;normal[i,tag]+=nf
   zero[i]+=bool(abs(fn)<=1e-9 and np.linalg.norm(f-nf)>1e-9)
 windows={}
 for name,(lo,hi) in d['windows_s'].items():
  mask=(sub['control_start_time_s']>=lo-1e-8)&(sub['control_start_time_s']<hi-1e-8);windows[name]={}
  for tag,label in enumerate(names):
   windows[name][label]=dict(sampled_force_integral_world_Ns=np.sum(F[mask,tag],axis=0)*.001,sampled_normal_integral_world_Ns=np.sum(normal[mask,tag],axis=0)*.001,sampled_tangent_integral_world_Ns=np.sum(F[mask,tag]-normal[mask,tag],axis=0)*.001,force_peak_norm_N=float(np.max(np.linalg.norm(F[mask,tag],axis=1))) if mask.any() else None)
 return dict(solves=n,windows=windows,zero_normal_nonzero_tangent_rows=int(zero.sum()),qualification=d['force']),dict(force_time_s=sub['time_s'],force_world_by_tag_N=F,normal_world_by_tag_N=normal)
def run(a):
 regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text());d=reg['definitions']
 for name,value in reg['sources'].items():assert binding(ROOT/name)==value,name
 fixture=module(FIXTURE,'i109_primary_fixed_fixture');route=fixture.make_route();out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);files={}
 for terrain in d['maps']:
  for variant in d['variants']:
   job=f'{terrain}_{variant}';p=a.campaign.resolve()/job;files[job]={k:p/name for k,name in dict(precision='precision.npz',summary='summary.json',features='feature_rows.jsonl',substeps='substeps.npz',outcome='outcome.json').items()}
 write(out/'registered_before_arrays.json',dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for x in files.values() for p in x.values()}));raw={k:arrays(p['precision']) for k,p in files.items()};reports={};series={};prefix={}
 for terrain in d['maps']:
  n,s0=raw[terrain+'_N'],raw[terrain+'_S0'];prefix[terrain]={k:exact(n[k][:1],s0[k][:1]) for k in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']};assert all(prefix[terrain].values()),terrain
  for variant in d['variants']:
   job=f'{terrain}_{variant}';p=raw[job];t=p['time_s'];assert len(t)>=2 and abs(t[0])<1e-8 and t[-1]<=d['end_s']+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8);assert np.array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1);expected=np.array([route(float(x)) for x in t]);np.testing.assert_allclose(p['exact_reference_xy'],expected[:,0],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_velocity_m_s'],expected[:,1],atol=1e-10,rtol=0);np.testing.assert_allclose(p['exact_reference_acceleration_m_s2'],expected[:,2],atol=1e-10,rtol=0)
   rows=[json.loads(x) for x in files[job]['features'].read_text().splitlines()];ledger=prior.ledger(p,rows,'N' if variant=='N' else 'S',d);s=signals(p,n,d);summary=json.loads(files[job]['summary'].read_text());report=summarize(p,s,summary,d);report.update(original_native_output_policy_unchanged=variant=='N',native_feedback_input_routing_verified=all(x['native_original_boundary_verified'] for x in rows),declared_output_policy_valid=True,policy_ledger=ledger,commands=core.command_metrics(p),contact_assignment=contacts(p),spatial=spatial(p,d),outer_outcome=json.loads(files[job]['outcome'].read_text()))
   assert np.all(p['native_observer_update_count']==1) and np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['mirror_previous_applied_matches_physical']);sub=arrays(files[job]['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][ii]);force,fseries=force_summary(sub,d);report['contact_forces']=force;reports[job]=report;series[job]={**s,**fseries}
 write(out/'report.json',dict(iteration='I-109',definitions=d,initial_physical_observer_prior_equal=prefix,cases=reports,all_six_cases_pass=all(x['performance_passed'] for x in reports.values()),no_old_Mars_parity_claim=True,no_automatic_adoption=True));np.savez_compressed(out/'signals.npz',**{job+'__'+k:v for job,s in series.items() for k,v in s.items() if isinstance(v,np.ndarray)})
 for terrain in d['maps']:
  fig,axs=plt.subplots(6,1,figsize=(11,13),sharex=True)
  for variant in d['variants']:
   job=f'{terrain}_{variant}';s=series[job];p=raw[job]
   for ax,key,scale in zip(axs[:5],['signed_cross_m','signed_along_clock_m','native_up_error_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=variant)
   axs[5].step(s['time_s'],p['exact_applied'][:,4],where='post',label=variant)
  for ax,label in zip(axs,['Signed cross (mm)','Along clock error (mm)','Native up error (deg)','Full angular speed (deg/s)','50ms root acceleration (m/s²)','Applied belt B (m/s)']):ax.set_ylabel(label);ax.set_xlim(0,d['end_s']);ax.grid(alpha=.2);ax.legend();ax.axvline(d['moving_end_s'],color='grey',ls=':')
  axs[-1].set_xlabel('Physical time (s)');fig.suptitle('I109 simple '+terrain+': N versus S0; all recorded data, fixed clock');fig.tight_layout();fig.savefig(out/(terrain+'.png'),dpi=130);fig.savefig(out/(terrain+'.pdf'));plt.close(fig)
 write(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean({job:dict(complete=x['complete_no_physical_failure'],passed=x['performance_passed'],failed=[c['name'] for c in x['performance_checks'] if not c['passed']]) for job,x in reports.items()})))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--campaign',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
