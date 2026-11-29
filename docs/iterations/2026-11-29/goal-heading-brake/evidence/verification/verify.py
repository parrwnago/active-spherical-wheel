"""I104 independent arithmetic, unchanged12 performance and declared goal scope.
No controller, primary scorer or feature code is imported. Prior independent
H/J math is reused; K's reaction/latch arithmetic is reconstructed here.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
PRIOR=ROOT/'results/goal_balance_release_20261129/verification/verify.py'
spec=importlib.util.spec_from_file_location('i104_independent_J',PRIOR);j=importlib.util.module_from_spec(spec);spec.loader.exec_module(j);z=j.z;v=j.v
binding=z.binding;save=z.save;DEFS=BASE/'evaluation/definitions.json'
def quintic(x):
 x=float(np.clip(x,0,1));return x*x*x*(10+x*(-15+6*x))
def schedule(i,active,mode,velocity,accel,yaw,stop,latch,target):
 eligible=bool(active and mode!='shift' and np.linalg.norm(velocity)<=.005 and np.linalg.norm(accel)<=1e-12)
 if latch is None:
  stop=(i if stop is None else stop) if eligible else None
  if stop is not None and i-stop>=50:latch=i;target=float(yaw)
 ramp=0. if latch is None else quintic((i-latch)/100.)
 return stop,latch,target,ramp,eligible

def reaction(yaw,target,world_z,vertical,loads,ramp):
 loads=np.asarray(loads);total=float(sum(loads));free=[k+1 for k in range(2) if loads[k]<=.05*total] if total>0 else []
 error=float((yaw-target+np.pi)%(2*np.pi)-np.pi);horizontal=float(np.sqrt(max(0.,1-vertical*vertical)));cap=min(.15,.05/max(horizontal,1e-6));eligible=bool(free and abs(vertical)>=.12);torque=np.zeros(5)
 if eligible:torque[free]=np.clip((.2*np.clip(error,-.5,.5)+.06*world_z)/vertical,-cap,cap)/len(free)
 return torque*ramp,dict(error=error,free=free,cap=cap,horizontal=horizontal,eligible=eligible)

class HMathRows:
 """Alias only variant name to reuse exact independent H consumer equations.
 Actual K variant and full heading ledger are audited in a separate pass.
 """
 def __init__(self,path):self.path=path
 def open(self):
  for line in self.path.open():
   row=json.loads(line);assert row['variant']=='K';row['variant']='H';yield json.dumps(row)

def streamK(path,p,constants):
 rawq,haudit=z.stream(HMathRows(path),p,constants);R=v.rotations(p['exact_qpos'][:,3:7]);stop=latch=target=None;held=None;initialheading=None;counts={};first=None;maxerr=0.;maxbudget=0.;rows=0
 for i,line in enumerate(path.open()):
  row=json.loads(line);d=row['feature'];g=d['goal_brake'];rows+=1;assert row['variant']=='K' and row['candidate_declared_boundary_verified']
  q=p['exact_qpos'][i];w,x,y,zz=q[3:7];yaw=float(np.arctan2(2*(w*zz+x*y),1-2*(y*y+zz*zz)));worldz=float(R[i,2]@p['exact_qvel'][i,3:6]);vertical=float((R[i]@np.array([np.cos(q[7]),0,-np.sin(q[7])]))[2]);loads=p['exact_estimated_support_loads_N'][i]
  if sum(loads)>.001:held=loads.copy()
  usedloads=np.zeros(4) if held is None else held
  velocity=np.asarray(row['requested_velocity']);acc=p['exact_reference_acceleration_m_s2'][i]
  stop,latch,target,ramp,eligible=schedule(i,d['normal_conditioner']['active'],d['mode'],velocity,acc,yaw,stop,latch,target)
  expected,diag=reaction(yaw,yaw if target is None else target,worldz,vertical,usedloads,ramp)
  np.testing.assert_allclose(g['yaw_rad'],yaw,atol=1e-12,rtol=0);np.testing.assert_allclose(g['world_z_rate_rad_s'],worldz,atol=1e-12,rtol=0);np.testing.assert_allclose(g['axis_vertical'],vertical,atol=1e-12,rtol=0);np.testing.assert_allclose(g['inferred_loads_N'],usedloads,atol=1e-12,rtol=0)
  assert g['control_index']==i and g['eligible_stop_intent']==eligible and g['stop_entry_control_index']==stop and g['latch_control_index']==latch and g['latched']==(latch is not None);np.testing.assert_allclose(g['ramp'],ramp,atol=1e-13,rtol=0)
  if target is not None:np.testing.assert_allclose(g['latched_heading_rad'],target,atol=1e-12,rtol=0)
  assert g['free_shell_indices']==diag['free'] and g['eligible']==diag['eligible'];np.testing.assert_allclose(g['error_rad'],diag['error'],atol=1e-12,rtol=0)
  np.testing.assert_array_equal(g['planned_velocity'],velocity);np.testing.assert_array_equal(g['planned_acceleration'],acc);assert d['original_heading_calls']==1 and d['additional_body_velocity_reads']==1
  if initialheading is None:initialheading=d['native_heading_reference_rad']
  assert d['native_heading_reference_rad']==initialheading;np.testing.assert_array_equal(d['native_heading_command'],np.zeros(5));np.testing.assert_allclose(d['goal_heading_command'],expected,atol=1e-12,rtol=0);np.testing.assert_allclose(d['used_heading_command'],expected,atol=1e-12,rtol=0);np.testing.assert_allclose(p['exact_heading_command'][i],expected,atol=1e-12,rtol=0)
  discrepancy=float(np.max(abs(p['exact_heading_command'][i]-expected)));maxerr=max(maxerr,discrepancy);maxbudget=max(maxbudget,sum(abs(expected))*diag['horizontal']);assert sum(abs(expected))<=.15+1e-12 and sum(abs(expected))*diag['horizontal']<=.05+1e-12
  assert not np.any(expected[[0,3,4]])
  if np.any(expected):
   assert i>=(latch or 0) and i>=24650 and row['declared_goal_heading_allowed']
   if first is None:first=i*.005
  counts[g['mode']]=counts.get(g['mode'],0)+1
 assert rows==len(p['time_s']);return rawq,dict(rows=rows,H_consumer_audit=haudit,heading_scope_verified=True,helper_first_nonzero_s=first,latch_s=None if latch is None else latch*.005,heading_ledger_max_abs=maxerr,maximum_horizontal_reaction_Nm=maxbudget,mode_rows=counts,native_free_heading=not bool(np.any(p['exact_heading_command'])),qualification='Original free-heading predicate reported honestly; unchanged12 performance gates are separate from this declared heading-policy validity. No physical-cause shares or stability proof.')

def register():
 out=HERE/'registered_stage03';out.mkdir(exist_ok=False);files=[Path(__file__),HERE/'test_contracts.py',PRIOR,j.PRIOR,z.PRIOR,z.w.OLDMATH,z.w.ROUTE,DEFS,z.I91DEFS,BASE/'feature/frozen_stage01/receipt.json',BASE/'feature/settings.json',j.OLD/'verification/registered_stage01/registration.json']
 save(out/'registration.json',dict(iteration='I-104',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},definitions=json.loads(DEFS.read_text()),constants=json.loads((j.OLD/'verification/registered_stage01/registration.json').read_text())['constants'],new_K_arrays_previously_read=True,implementation_amendment='Post-recording verifier-only ramp roundoff tolerance1e-15to1e-13 after1.11e-15 discrepancy; priorfrozenverification/source/failedoutputretained. No policy/scoring/physical changes.',scope='Direct unchanged full12 performance checks, used/raw-current-native targets, fixed windows; independent reaction sign, inferred free-shell/axis/worldrate reconstruction, latch/dwell/ramp, heading ledger+caps and79prefix. K aliases variant only for prior independently audited H normal/support/target equations. No controller/primary/feature import; no paired1msforce claim.'))
 for p in files:
  dst=out/'source'/p.relative_to(ROOT);dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)

def run(a):
 regpath=HERE/'registered_stage03/registration.json';reg=json.loads(regpath.read_text())
 for name,expected in reg['sources'].items():assert binding(ROOT/name)==expected,name
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);roots=dict(N=j.OLD/'campaign/eight_p090_N',H=j.OLD/'campaign/eight_p090_H',J=ROOT/'results/goal_balance_release_20261129/campaign/eight_p090_J',K=a.candidate.resolve());paths={k:dict(precision=o/'child/campaign/runs/eight_p090_N/precision.npz',features=o/'feature_rows.jsonl',summary=o/'child/campaign/runs/eight_p090_N/summary.json',outcome=o/'outcome.json') for k,o in roots.items()};paths['K']['substeps']=roots['K']/'substeps.npz'
 save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for g in paths.values() for p in g.values()}));data={k:v.load(p['precision']) for k,p in paths.items()}
 spec=importlib.util.spec_from_file_location('i104_independent_route',z.w.ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('eight');line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
 used={};raw={};windows={};audits={};d91=json.loads(z.I91DEFS.read_text())
 for arm,p in data.items():
  rawq,audit=(streamK(paths[arm]['features'],p,reg['constants']) if arm=='K' else j.streamJ(paths[arm]['features'],p,reg['constants']) if arm=='J' else z.stream(paths[arm]['features'],p,reg['constants']));audits[arm]=audit
  series=v.series(p,[dict(raw_native_reference_quat=q) for q in rawq],line,{k:x[:len(p['time_s'])] for k,x in data['N'].items()});summary=json.loads(paths[arm]['summary'].read_text());used[arm]=z.strict(p,series,summary,d91);raw[arm]=z.strict(p,series,summary,d91,True);windows[arm]={}
  for name,(lo,hi) in reg['definitions']['windows'].items():
   mask=v.mask(p['time_s'],lo,hi);windows[arm][name]={}
   for key in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2']:
    valid=mask.copy()
    if key.startswith('acceleration'):valid[:10]=False;valid[10:]&=mask[:-10]
    windows[arm][name][key]=v.stats(p['time_s'],series[key],valid)
  np.testing.assert_array_equal(p['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(len(p['time_s']),1)));assert v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds'])) and v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);assert np.max(abs(sum(p[k] for k in z.COMPONENTS)-p['exact_applied']))<1e-11
  assert np.all(p['native_observer_update_count']==1) and np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['native_feedback_boundary_verified']) and np.all(p['mirror_previous_applied_matches_physical'])
 H,K=data['H'],data['K'];n=len(K['time_s']);diff={k:v.firstdiff(H[k][:n],K[k]) for k in H};first=min([i for i in diff.values() if i is not None],default=None);applied=diff['exact_applied']
 if first is not None:
  for key in H:assert v.exact(H[key][:first],K[key][:first]),key
 if applied is not None:
  for key in v.PHYSICAL:assert v.exact(H[key][:applied+1],K[key][:applied+1]),key
 assert len(diff)==79;sub=v.load(paths['K']['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],K['exact_applied'][ii])
 if n==26601:assert len(ii)==11000
 outcome=json.loads(paths['K']['outcome'].read_text());assert outcome['native_free_heading']==audits['K']['native_free_heading'] and outcome['declared_goal_heading_scope_verified']
 scope=bool(outcome['declared_goal_heading_scope_verified'] and outcome['H_prefix_parity_passed'] and outcome['source_inputs_unchanged']);assert scope
 policy={key:dict(valid=scope,declared_goal_scope_verified=scope,native_free_heading_actual=audits['K']['native_free_heading'],original_native_evidence_valid=bool(audits['K']['native_free_heading']),original_native_decision=score['decision'] if audits['K']['native_free_heading'] else 'INVALID_EVIDENCE',all12_performance_checks_passed=score['performance_passed'],performance_thresholds_unchanged=True) for key,score in [('used_target',used['K']),('raw_current_native_target',raw['K'])]}
 report=dict(iteration='I-104',declared_goal_policy_validity=policy,full_route_used=used,full_route_raw_current_native=raw,windows=windows,feature_audits=audits,H_K_first_difference_s={k:None if i is None else float(K['time_s'][i]) for k,i in diff.items()},all79_pre_effect_exact=True,physical_through_first_applied_exact=True,substep_audit=dict(rows=len(ii),complete_holds=len(ii)//5,actual_held_input_matches=True,paired_force_causal_claim=False),native_free_heading=audits['K']['native_free_heading'],declared_goal_heading_scope_verified=True,no_automatic_adoption=True,decision='DECLARED_GOAL_POLICY_PERFORMANCE_PASS_REQUIRES_ROOT_REVIEW' if scope and used['K']['performance_passed'] and raw['K']['performance_passed'] else 'DECLARED_GOAL_POLICY_LIMITATIONS_REMAIN')
 save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(decision=report['decision'],Kused=used['K']['performance_passed'],Kraw=raw['K']['performance_passed'],audit=audits['K'])))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
