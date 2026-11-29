"""I108 primary scoring; unchanged I91 performance thresholds, explicit post-native B policy."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I91=ROOT/'results/baseline_trajectory_suite_20261128';CORE=I91/'evaluation/core.py';DEFS=HERE/'definitions.json'
OLD=I91/'campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz'
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def binding(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
 if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
 if isinstance(v,(list,tuple)):return [clean(x) for x in v]
 if isinstance(v,np.ndarray):return clean(v.tolist())
 if isinstance(v,np.generic):return clean(v.item())
 if isinstance(v,float) and not np.isfinite(v):return None
 return v
def write(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def arrays(p):
 with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def exact(x,y):return x.dtype==y.dtype and x.shape==y.shape and x.tobytes()==y.tobytes()
def register():
 out=HERE/'registered_stage03';out.mkdir(parents=True,exist_ok=False)
 files=[Path(__file__).resolve(),DEFS,CORE,I91/'evaluation/definitions.json',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
 write(out/'registration.json',dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),definitions=json.loads(DEFS.read_text()),sources={str(p.relative_to(ROOT)):binding(p) for p in files},known_baseline=binding(OLD),new_arrays_opened=False,scope='Prospective definitions and primary arithmetic; performance12unchanged, pairedcontinuationseparate.'))
 for p in files:
  target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def paths(outer):
 p=outer/'child/campaign/runs/straight_m100_N/precision.npz';return dict(precision=p,summary=p.with_name('summary.json'),features=outer/'feature_rows.jsonl',outcome=outer/'outcome.json',substeps=outer/'substeps.npz')
def stat(t,x,m):
 ids=np.flatnonzero(m&np.isfinite(x))
 if not len(ids):return None
 j=ids[np.argmax(x[ids])];return dict(maximum=float(x[j]),peak_time_s=float(t[j]),rms=float(np.sqrt(np.mean(x[ids]**2))))
def ledger(raw,rows,arm,d):
 n=len(raw['time_s']);assert len(rows)==n;delta=np.zeros((n,5));applied_delta=np.zeros((n,5));active=np.zeros(n,bool);alpha=np.zeros(n);fallback=0
 native=sum(raw[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
 for i,row in enumerate(rows):
  assert abs(row['time_s']-raw['time_s'][i])<1e-8
  assert row['native_original_boundary_verified']
  np.testing.assert_allclose(raw['exact_lqr_command'][i],-raw['exact_feedback_gain'][i]@raw['exact_error'][i],atol=1e-11,rtol=0)
  if arm=='N':continue
  assert row['candidate_declared_boundary_verified'];f=row['feature'];active[i]=f['enabled'];alpha[i]=f['alpha_after'];delta[i]=f['handoff_command_delta'];applied_delta[i]=f['actual_input_delta'];fallback+=bool(f['enabled'] and not f['matching_available'])
  np.testing.assert_allclose(f['native_requested'],native[i],atol=1e-11,rtol=0)
  np.testing.assert_array_equal(f['used_requested'],raw['exact_requested'][i]);np.testing.assert_array_equal(f['used_applied'],raw['exact_applied'][i]);np.testing.assert_array_equal(f['previous_applied'],raw['exact_previous_applied'][i])
  np.testing.assert_allclose(f['native_requested']+delta[i],f['used_requested'],atol=1e-11,rtol=0)
  np.testing.assert_array_equal(np.clip(f['native_requested'],-raw['exact_input_bounds'][i],raw['exact_input_bounds'][i]),f['native_applied'])
  np.testing.assert_allclose(np.asarray(f['used_applied'])-f['native_applied'],applied_delta[i],atol=1e-11,rtol=0)
  assert not np.any(delta[i,:4]) and not np.any(applied_delta[i,:4])
  assert active[i]==(i>=d['enabled_from_control_index'])
  assert f['control_index']==i
 np.testing.assert_allclose(native+delta,raw['exact_requested'],atol=1e-11,rtol=0)
 np.testing.assert_array_equal(np.clip(raw['exact_requested'],-raw['exact_input_bounds'],raw['exact_input_bounds']),raw['exact_applied'])
 np.testing.assert_allclose(raw['exact_requested']+raw['exact_clipping_command_delta'],raw['exact_applied'],atol=1e-11,rtol=0)
 np.testing.assert_array_equal(raw['exact_previous_applied'][1:],raw['exact_applied'][:-1])
 held=raw['command_held_after_row'];eligible=active&held;steps=abs(raw['exact_applied'][:,4]-raw['exact_previous_applied'][:,4]);ids=np.flatnonzero(np.any(applied_delta!=0,axis=1))
 return dict(enabled_clock_held_B_step_max_m_s=float(steps[held&(raw['time_s']>=d['enabled_from_s']-1e-8)].max()),command_closure_max_abs=float(np.max(abs(native+delta-raw['exact_requested']))),native_lqr_ledger_preserved=True,active_held_rows=int(eligible.sum()),nonzero_applied_delta_rows=len(ids),first_applied_delta_s=float(raw['time_s'][ids[0]]) if len(ids) else None,postnative_delta_peak_abs=np.max(abs(delta),axis=0),actual_input_delta_peak_abs=np.max(abs(applied_delta),axis=0),max_enabled_held_B_step_m_s=float(steps[eligible].max()) if eligible.any() else None,B_slew_bound_passed=bool(not eligible.any() or np.all(steps[eligible]<=d['B_step_limit_m_s']+1e-12)),fallback_rows=fallback,alpha_range=[float(alpha[active].min()),float(alpha[active].max())] if active.any() else None)
def paired(arms,d):
 n,c=arms['N'],arms['S'];g=[];tol=d['paired_continuation']['numeric_tolerance']
 def add(name,value,limit,passed):g.append(dict(name=name,actual=value,limit=limit,passed=bool(passed)))
 hi=lambda a,w,k:a['windows'][w][k]['maximum']
 add('event_path_peak_strictly_lower',hi(c,'event','geometric_error_m'),hi(n,'event','geometric_error_m'),hi(c,'event','geometric_error_m')<hi(n,'event','geometric_error_m'))
 add('B_held_step_bound',c['policy_ledger']['max_enabled_held_B_step_m_s'],d['B_step_limit_m_s'],c['policy_ledger']['B_slew_bound_passed'])
 before={x['name']:x['passed'] for x in n['strict_I91']['performance_checks']};after={x['name']:x['passed'] for x in c['strict_I91']['performance_checks']};new=[k for k in before if before[k] and not after[k]];add('no_new_I91_failure',new,[],not new)
 for window,keys in [('full',d['paired_continuation']['whole_peaks_no_worse']),('final',d['paired_continuation']['final_peaks_no_worse'])]:
  for k in keys:add(window+'_'+k+'_no_worse',hi(c,window,k),hi(n,window,k),hi(c,window,k)<=hi(n,window,k)+tol)
 return g
def run(a):
 regpath=HERE/'registered_stage03/registration.json';reg=json.loads(regpath.read_text());d=reg['definitions'];assert json.loads(DEFS.read_text())==d
 for name,b in reg['sources'].items():assert binding(ROOT/name)==b,name
 assert binding(OLD)==reg['known_baseline'];pp={arm:paths(outer.resolve()) for arm,outer in [('N',a.native),('S',a.candidate)]};out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
 write(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for p in [OLD,*[p for family in pp.values() for p in family.values()]]}))
 spec=importlib.util.spec_from_file_location('i108_original_primary_core',CORE);core=importlib.util.module_from_spec(spec);spec.loader.exec_module(core)
 raw={k:arrays(p['precision']) for k,p in pp.items()};old=arrays(OLD);assert set(old)==set(raw['N'])==set(raw['S']) and len(old)==79
 parity={k:exact(raw['N'][k],v) for k,v in old.items()};assert all(parity.values());t=raw['N']['time_s'];assert len(t)==d['expected_rows'] and np.array_equal(t,raw['S']['time_s'])
 pre=t<20-1e-8;prefix={k:exact(raw['N'][k][pre],raw['S'][k][pre]) for k in old};assert all(prefix.values())
 first={}
 for k in old:
  aa=np.ascontiguousarray(raw['N'][k]).view(np.uint8).reshape(len(t),-1);bb=np.ascontiguousarray(raw['S'][k]).view(np.uint8).reshape(len(t),-1);ids=np.flatnonzero(np.any(aa!=bb,axis=1));first[k]=float(t[ids[0]]) if len(ids) else None
 through=t<=20+1e-8
 for k in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']:assert exact(raw['N'][k][through],raw['S'][k][through]),k
 d91=json.loads((I91/'evaluation/definitions.json').read_text());saved=core.legacy.rotation(raw['N']['exact_reference_quat'])[:,:,2];reports={};series={}
 for arm,p in raw.items():
  s=core.signals(p,'straight');up=core.legacy.rotation(p['exact_qpos'][:,3:7])[:,:,2];s['saved_N_up_error_deg']=np.degrees(np.arctan2(np.linalg.norm(np.cross(up,saved),axis=1),np.sum(up*saved,axis=1)));acc=np.full(len(t),np.nan);acc[10:]=np.linalg.norm((p['exact_qvel'][10:,:3]-p['exact_qvel'][:-10,:3])/.05,axis=1);s['acceleration_50ms_3d_m_s2']=acc
  windows={}
  for name,(lo,hi) in d['windows'].items():
   mask=core.mask(t,lo,hi);windows[name]={}
   for k in KEYS:
    m=mask.copy()
    if k.startswith('acceleration'):m[:10]=False;m[10:]&=mask[:-10]
    windows[name][k]=stat(t,s[k],m)
  rows=[json.loads(x) for x in pp[arm]['features'].read_text().splitlines()];audit=ledger(p,rows,arm,d);summary=json.loads(pp[arm]['summary'].read_text());strict,_=core.summarize(p,summary,'straight',d91)
  snaps=[]
  for clock in d['snapshots_s']:
   i=int(round(clock/.005));snaps.append(dict(time_s=t[i],signals={k:float(s[k][i]) for k in KEYS if np.isfinite(s[k][i])},truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],preceding_input=p['exact_previous_applied'][i],new_input_after_state=p['exact_applied'][i],feature=rows[i]))
  reports[arm]=dict(rows=len(t),windows=windows,strict_I91=strict,original_native_output_policy_unchanged=arm=='N',native_feedback_input_routing_verified=all(row['native_original_boundary_verified'] for row in rows),declared_output_policy_valid=True,original_native_only_evidence_valid=bool(strict['evidence_valid'] and arm=='N'),original_native_only_decision=strict['decision'] if arm=='N' else 'INVALID_EVIDENCE',integrity_semantics='Inherited native_feedback flag validates native INPUT routing; S output is separately declared and changed.',policy_ledger=audit,snapshots=snaps,outer_outcome=json.loads(pp[arm]['outcome'].read_text()));series[arm]=s
 g=paired(reports,d);report=dict(iteration='I-108',definitions=d,native_all79_parity=parity,upstream_all79_parity=prefix,first_difference_s=first,arms=reports,paired_continuation=g,paired_continuation_passed=all(x['passed'] for x in g),decision='RETAIN_RESEARCH_CANDIDATE_ONLY' if all(x['passed'] for x in g) else 'PAIRED_CONTINUATION_FAILED',no_default_change=True)
 write(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{arm+'__'+k:v for arm,s in series.items() for k,v in s.items() if isinstance(v,np.ndarray) and v.shape[:1]==(len(t),)})
 for label,lim in [('event',(20,24)),('full',(0,45))]:
  fig,axs=plt.subplots(6,1,figsize=(11,13),sharex=True)
  for arm,s in series.items():
   for ax,k,scale in zip(axs[:5],['geometric_error_m','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1,1,180/np.pi,1]):ax.plot(t,s[k]*scale,label=arm)
   axs[5].step(t,raw[arm]['exact_applied'][:,4],where='post',label=arm)
  for ax,y in zip(axs,['Path distance (mm)','Native up error (deg)','Absolute tilt (deg)','Total rotation (deg/s)','50ms acceleration (m/s²)','Applied belt B (m/s)']):ax.set_ylabel(y);ax.set_xlim(*lim);ax.grid(alpha=.2);ax.legend()
  axs[-1].set_xlabel('Physical time (s)');fig.suptitle('I108: continuous belt matching / feedback takeover; recorded native vs S');fig.tight_layout();fig.savefig(out/(label+'.png'),dpi=130);fig.savefig(out/(label+'.pdf'));plt.close(fig)
 write(out/'manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean(dict(output=str(out),decision=report['decision'],gates=g))))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
