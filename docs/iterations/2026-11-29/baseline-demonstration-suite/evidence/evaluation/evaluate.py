"""I113 official route-generic native-baseline metrics; legacy projections not used."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'registered_stage01/registration.json';FIXTURE=BASE/'fixture/terrain_route.py';OLD=ROOT/'results/simple_terrain_handoff_20261129/evaluation/evaluate.py'
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
old=module(OLD,'i113_fixed_i109_application_metrics');core=old.core;bind,save,load=old.binding,old.write,old.arrays

def frame_errors(xy,reference,tangent):
 error=np.asarray(xy)-np.asarray(reference);tangent=np.asarray(tangent);normal=np.column_stack([-tangent[:,1],tangent[:,0]])
 return np.linalg.norm(error,axis=1),np.einsum('ni,ni->n',error,tangent),np.einsum('ni,ni->n',error,normal)

def sources():
 return [Path(__file__),HERE/'definitions.json',HERE/'test_contracts.py',FIXTURE,BASE/'fixture/settings.json',BASE/'protocol/design_scope_stage01.json',OLD,old.I108,old.I91,core.LEGACY_PATH]

def register():
 d=json.loads((HERE/'definitions.json').read_text());REG.parent.mkdir(exist_ok=False);prior=ROOT/'results/simple_terrain_handoff_20261129/campaign/flat_N/precision.npz';save(REG,dict(iteration='I-113',definitions=d,sources={str(p.relative_to(ROOT)):bind(p) for p in sources()},prior_input={str(prior.relative_to(ROOT)):bind(prior)},new_case_arrays_opened=False,scope='Original12I109applicationcriteria with declaredrouteclocks; routegeneric tracking fromrawpose/analyticreference only. Old summary fixedinitialaxis projections are provenance, never officialcurve errors.'))
 for p in sources():q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)

def clock(d,route_id,path):
 stop=d['start_s']+d['moving_duration_s'][route_id];end=d['end_s'][route_id];goal=np.asarray(path(stop)[0]);origin=np.asarray(path(0.)[0]);return dict(d,start_s=d['start_s'],moving_end_s=stop,end_s=end,final_start_s=end-d['final_span_s'],expected_complete_rows=int(round(end/.005))+1,goal_xy_m=goal.tolist(),start_xy_m=origin.tolist(),windows_s=dict(whole=[0.,end],moving=[d['start_s'],stop],goal=[stop,end],final=[end-d['final_span_s'],end]))

def signals(p,path,route_id,terrain_id,fixture,d):
 t=p['time_s'];q=p['exact_qpos'];v=p['exact_qvel'];expected=np.array([path(float(x)) for x in t]);ref,refvel,refacc=expected[:,0],expected[:,1],expected[:,2];tangent=np.asarray([fixture.phase_tangent(path,float(x)) for x in t]);timed,along,cross=frame_errors(q[:,:2],ref,tangent);R=core.legacy.rotation(q[:,3:7]);up=R[:,:,2];target=core.legacy.rotation(p['exact_reference_quat'])[:,:,2];angle=lambda a,b:np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.sum(a*b,axis=1)));angular=np.einsum('nij,nj->ni',R,v[:,3:6]);acc=np.full(len(t),np.nan)
 if len(t)>10:acc[10:]=np.linalg.norm(v[10:,:3]-v[:-10,:3],axis=1)/.05
 geom=fixture.samples(route_id,terrain_id,count=d['geometry_samples'])['xy_m'];frame=fixture.site_spec(terrain_id);rotation=np.asarray(frame['rotation']);origin=np.asarray(frame['origin_m']);phase=np.array([fixture.reference_phase(path,float(x))[0] for x in t]);own=angle(up,target)
 return dict(time_s=t,xy=q[:,:2],local_xy=(q[:,:2]-origin)@rotation,path_xy=geom,path_local_xy=(geom-origin)@rotation,reference_xy=ref,reference_velocity_m_s=refvel,reference_acceleration_m_s2=refacc,reference_tangent=tangent,reference_phase_u=phase,normalized_motion_clock=np.clip((t-d['start_s'])/d['moving_duration_s'][route_id],0,1),timed_error_m=timed,geometric_error_m=core.legacy.polyline_distance(q[:,:2],geom),goal_distance_m=np.linalg.norm(q[:,:2]-np.asarray(d['goal_xy_m']),axis=1),xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),timed_velocity_residual_m_s=np.linalg.norm(v[:,:2]-refvel,axis=1),native_up_error_deg=own,saved_N_up_error_deg=own,absolute_tilt_deg=angle(up,np.tile([0.,0.,1.],(len(t),1))),total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),world_z_speed_abs_rad_s=abs(angular[:,2]),acceleration_50ms_3d_m_s2=acc,signed_cross_m=cross,signed_along_clock_m=along,abs_signed_cross_m=abs(cross),abs_signed_along_clock_m=abs(along))

def reduce_case(case,campaign,fixture,d):
 terrain_id,route_id,_=case.split('_');outer=campaign/case;p=load(outer/'precision.npz');summary=json.loads((outer/'summary.json').read_text());path=fixture.make_route(route_id,terrain_id);cd=clock(d,route_id,path);t=p['time_s'];assert len(t)>1 and abs(t[0])<1e-8 and t[-1]<=cd['end_s']+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8);np.testing.assert_array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1);s=signals(p,path,route_id,terrain_id,fixture,cd)
 for k,key in [('exact_reference_xy','reference_xy'),('exact_reference_velocity_m_s','reference_velocity_m_s'),('exact_reference_acceleration_m_s2','reference_acceleration_m_s2')]:np.testing.assert_allclose(p[k],s[key],atol=1e-10,rtol=0)
 command=core.command_metrics(p);assert command['applied_bounds_ok'] and command['clip_identity'] and command['previous_applied_identity'];np.testing.assert_array_equal(p['exact_input_bounds'],np.tile(d['actuation']['operating'],(len(t),1)));assert np.all(p['native_observer_update_count']==1) and np.all(p['native_feedback_boundary_verified']) and np.all(p['original_native_output_policy_unchanged']) and np.all(p['declared_output_boundary_verified']) and np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['mirror_previous_applied_matches_physical']);assert not np.any(p['exact_heading_command'])
 report=old.summarize(p,s,summary,cd);report['decision']='PASS_DECLARED_DEMO_CASE' if report['performance_passed'] else 'LIMITATIONS_REMAIN';report.update(case_id=case,terrain_id=terrain_id,route_id=route_id,clock=dict(start_s=cd['start_s'],moving_end_s=cd['moving_end_s'],end_s=cd['end_s'],final_start_s=cd['final_start_s']),map_frame=fixture.site_spec(terrain_id),route_spec=path.spec(),commands=command,contact_assignment=old.contacts(p),legacy_summary_qualification='Original summary is retained asprovenance; its cross/along usesinitialfixed path.direction and is not official S/eight tracking. Officialerrors recomputed fromraw q/v andknown analyticroute.',geometry_qualification=d['tracking'],outer_outcome=json.loads((outer/'outcome.json').read_text()),actual_local_xy_bounds=[s['local_xy'].min(axis=0),s['local_xy'].max(axis=0)],evidence_valid=True,controller='N: unchanged nativeLQR/observer/contactFF/120msgeometricprep; freeheading')
 report['true_goal_hold_coverage']=bool(t[-1]>=cd['end_s']-1e-8 and t[0]<=cd['moving_end_s']+1e-8);report['official_trajectory_metrics_from_raw']=True
 return report,s

def plot(route_id,series,out,d):
 fig,axes=plt.subplots(4,2,figsize=(13,13));colors=['#2673ac','#cc7b00','#ad2c41'];end=d['end_s'][route_id];stop=d['start_s']+d['moving_duration_s'][route_id]
 for terrain,color in zip(d['maps'],colors):
  s=series[terrain+'_'+route_id+'_N'];t=s['time_s'];axes[0,0].plot(s['local_xy'][:,0],s['local_xy'][:,1],label=terrain,color=color);axes[0,1].plot(t,s['timed_error_m']*1000,label=terrain,color=color)
  for ax,key,scale in [(axes[1,0],'geometric_error_m',1000),(axes[1,1],'signed_cross_m',1000),(axes[2,0],'signed_along_clock_m',1000),(axes[2,1],'timed_velocity_residual_m_s',1000),(axes[3,0],'native_up_error_deg',1),(axes[3,1],'total_angular_speed_rad_s',180/np.pi)]:ax.plot(t,s[key]*scale,label=terrain,color=color)
 path=series['flat_'+route_id+'_N']['path_local_xy'];axes[0,0].plot(path[:,0],path[:,1],'--',label='Nominal localpath',color='#444444');axes[0,0].set(xlabel='Local X(m)',ylabel='Local Y(m)',aspect='equal')
 for ax,label in [(axes[0,1],'Timed XY error(mm)'),(axes[1,0],'Nearest spatial distance(mm)'),(axes[1,1],'Phase-local signed cross(mm)'),(axes[2,0],'Phase-local signed along(mm)'),(axes[2,1],'Nominal velocity residual(mm/s)'),(axes[3,0],'Body→native target(deg)'),(axes[3,1],'Full angular speed(deg/s)')]:ax.set(xlabel='Physical time(s)',ylabel=label,xlim=(0,end));ax.axvline(stop,color='gray',ls=':');ax.axvspan(end-2,end,color='gray',alpha=.1)
 for ax in axes.flat:ax.grid(alpha=.2);ax.legend(fontsize=8)
 fig.suptitle('I113 '+route_id+': nine-case demo scope; no terrain-only causal comparison',size=15);fig.tight_layout();fig.savefig(out/(route_id+'.png'),dpi=150);fig.savefig(out/(route_id+'.pdf'));plt.close(fig)

def run(a):
 reg=json.loads(REG.read_text());d=reg['definitions']
 for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
 for name,value in reg['prior_input'].items():assert bind(ROOT/name)==value,name
 cases=[x for x in d['case_ids'] if a.route is None or x.split('_')[1]==a.route];lead=a.campaign.resolve()/'flat_straight_N/precision.npz';prior=ROOT/'results/simple_terrain_handoff_20261129/campaign/flat_N/precision.npz';paths=[a.campaign.resolve()/case/name for case in cases for name in ['precision.npz','summary.json','rollout.npz','outcome.json']]+[lead,prior];out=a.output.resolve();out.mkdir(exist_ok=False);save(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths},cases=cases,scope='Onlyactualclosedcases; plannedclocks unchanged. Partialgroupsare notfullninecases.'));fixture=module(FIXTURE,'i113_frozen_fixture');reports={};series={};new,original=load(lead),load(prior);parity={key:old.exact(new[key],original[key]) for key in original};assert set(new)==set(original) and len(parity)==50 and all(parity.values())
 for case in cases:reports[case],series[case]=reduce_case(case,a.campaign.resolve(),fixture,d)
 save(out/'report.json',dict(iteration='I-113',definitions=d,cases=reports,case_count=len(cases),full_nine_case_suite=len(cases)==9,lead_I109_all50_exact=parity,all_selected_cases_pass=all(x['performance_passed'] for x in reports.values()),no_controller_change=True,no_numerical_terrain_improvement_claim=True));np.savez_compressed(out/'signals.npz',**{case+'__'+name:value for case,s in series.items() for name,value in s.items()})
 for route_id in d['routes']:
  if all(terrain+'_'+route_id+'_N' in series for terrain in d['maps']):plot(route_id,series,out,d)
 save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(old.clean({case:dict(complete=row['complete_no_physical_failure'],passed=row['performance_passed'],failed=[x['name'] for x in row['performance_checks'] if not x['passed']]) for case,row in reports.items()})))

def aggregate(a):
 reg=json.loads(REG.read_text());d=reg['definitions']
 for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
 paths=[p.resolve() for p in a.reports];assert len(paths)==3;inputs=paths+[p.with_name('signals.npz') for p in paths];out=a.output.resolve();out.mkdir(exist_ok=False);save(out/'registered_before_reports.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Aggregate the threeclosedroute groups without recomputing or changing anycase metric/gate.'))
 cases={};series={};parity=None
 for path in paths:
  report=json.loads(path.read_text());assert report['definitions']==d and report['case_count']==3 and not report['full_nine_case_suite'];assert not set(cases)&set(report['cases']);cases.update(report['cases']);assert all(report['lead_I109_all50_exact'].values())
  if parity is None:parity=report['lead_I109_all50_exact']
  else:assert parity==report['lead_I109_all50_exact']
  with np.load(path.with_name('signals.npz'),allow_pickle=False) as z:
   for key in z.files:assert key not in series;series[key]=z[key].copy()
 assert set(cases)==set(d['case_ids']);save(out/'report.json',dict(iteration='I-113',definitions=d,cases=cases,case_count=9,full_nine_case_suite=True,lead_I109_all50_exact=parity,all_selected_cases_pass=all(x['performance_passed'] for x in cases.values()),no_controller_change=True,no_numerical_terrain_improvement_claim=True,aggregation='Three sealed route-group numeric reports unchanged; no metric or acceptance modification.'));np.savez_compressed(out/'signals.npz',**series)
 for route_id in d['routes']:
  group=next(path.parent for path in paths if (path.parent/(route_id+'.png')).exists())
  for ext in ['png','pdf']:shutil.copy2(group/(route_id+'.'+ext),out/(route_id+'.'+ext))
 save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(cases=9,all_passed=all(x['performance_passed'] for x in cases.values()))))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--aggregate',action='store_true');p.add_argument('--reports',nargs='+',type=Path);p.add_argument('--campaign',type=Path);p.add_argument('--route',choices=['straight','s','eight']);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else aggregate(a) if a.aggregate else run(a)
