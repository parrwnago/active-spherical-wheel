"""I106 read-only comparison: low speed symptom vs command/headroom/transfer."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent;DEFS=HERE/'definitions.json';CASE='eight_p090_N'
FOLDERS={'N':ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/eight_p090_N','R94':ROOT/'results/gap_hold_probe_20261128/campaign/release45_stage01','G95':ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/eight_p090_G','E97':ROOT/'results/gap_drive_strength_20261129/campaign/eight_p090_E','H99':ROOT/'results/gap_coordinated_recovery_20261129/campaign/eight_p090_H'}
N94=ROOT/'results/gap_hold_probe_20261128/campaign/native45_stage01';SIDES={'N':N94/'hold_rows.jsonl','R94':FOLDERS['R94']/'hold_rows.jsonl',**{a:FOLDERS[a]/'feature_rows.jsonl' for a in ['G95','E97','H99']}}
FIELDS=['time_s','exact_qpos','exact_qvel','exact_reference_xy','exact_reference_velocity_m_s','exact_reference_quvel','exact_feedback_reference_qvel','exact_input_bounds','exact_applied','exact_previous_applied','exact_requested','command_held_after_row','exact_feedback_gain','exact_error','exact_lqr_command','exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta','exact_estimated_support_loads_N','truth_patch_loads_N','exact_estimated_normal','exact_reference_quat']
FIELDS=[x for x in FIELDS if x!='exact_reference_quvel']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 return x
def save(p,x):
 with p.open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def precision(o):return o/'child/campaign/runs'/CASE/'precision.npz'
def mask(t,lo,hi):return (t>=lo-1e-8)&(t<=hi+1e-8)
def heldmask(t,lo,hi):return (t>=lo-1e-8)&(t<hi-1e-8)
def spans(t,m):
 ids=np.flatnonzero(m);out=[]
 if not len(ids):return out
 starts=np.r_[0,np.flatnonzero(np.diff(ids)!=1)+1];ends=np.r_[starts[1:]-1,len(ids)-1]
 for a,b in zip(starts,ends):
  first,last=ids[a],ids[b]
  if t[last]-t[first]>=.5-1e-8:out.append(dict(start_s=t[first],last_sample_s=t[last],span_s=t[last]-t[first],samples=int(last-first+1)))
 return out
def tilt(q):
 q=q/np.linalg.norm(q,axis=1)[:,None];w,x,y,z=q.T;up=np.c_[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];return np.degrees(np.arctan2(np.linalg.norm(up[:,:2],axis=1),up[:,2]))
def stats(x):return dict(minimum=np.min(x,axis=0),mean=np.mean(x,axis=0),maximum=np.max(x,axis=0),rms=np.sqrt(np.mean(x*x,axis=0)))
def register():
 out=HERE/'registered_stage01';out.mkdir(exist_ok=False);files=[Path(__file__),DEFS,ROOT/'GAZEBO.md',ROOT/'src/spherical_wheel/gazebo/experiments.py',ROOT/'src/spherical_wheel/gazebo/bridge.py',ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'src/spherical_wheel/contact_sensing.py',ROOT/'src/spherical_wheel/gap_recovery.py',ROOT/'results/gap_drive_strength_20261129/feature/escape.py',ROOT/'results/gap_coordinated_recovery_20261129/feature/adapter.py']
 inputs=[*[precision(o) for o in FOLDERS.values()],*[o/'child/campaign/runs'/CASE/'summary.json' for o in FOLDERS.values()],precision(N94),*SIDES.values(),*[o/'outcome.json' for a,o in FOLDERS.items() if a!='N']]
 save(out/'registration.json',dict(iteration='I-106',utc=datetime.now(timezone.utc).isoformat(),definitions=json.loads(DEFS.read_text()),sources={str(p.relative_to(ROOT)):bind(p) for p in files},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Priorreports/firstrowschemas alreadyinspected; before ownnewarrayreductions. Saveddataonly, no causaltest/higherapproachtrial or newcontrol. Originalsidecar/precision/sourceimmutable.'))
 for p in files:
  d=out/'source'/p.relative_to(ROOT);d.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,d)
def side(arm,p):
 n=len(p['time_s']);native=np.zeros(n,bool);passed=np.zeros(n,bool);extra=np.zeros((n,5));offset=np.zeros(n);mode=['native']*n;control=p['exact_estimated_normal'].copy();rows=0
 for i,line in enumerate(SIDES[arm].open()):
  if i>=n:break
  row=json.loads(line);assert abs(row['time_s']-p['time_s'][i])<1e-8;est=row if arm in ['N','R94'] else row['estimator'];native[i]=est['native_hold_axis'];passed[i]=est['passed_hold_axis'];np.testing.assert_array_equal(row['requested_velocity'],p['exact_reference_velocity_m_s'][i]);rows+=1
  f=row.get('feature',{})
  if arm=='E97':extra[i]=f['extra_presync_command']
  if arm in ['G95','H99']:offset[i]=np.degrees(np.linalg.norm(f['delivered_offset_rad']));mode[i]=f['mode']
  if arm=='H99':control[i]=f['control_normal']
 assert rows==n
 return dict(native_hold=native,passed_hold=passed,extra=extra,offset=offset,mode=mode,control=control)
def run(a):
 regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
 for name,expected in {**reg['sources'],**reg['inputs']}.items():assert bind(ROOT/name)==expected,name
 out=a.output;out.mkdir(exist_ok=False);save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=bind(regpath),inputs=reg['inputs']));d=reg['definitions'];p={}
 for arm,o in FOLDERS.items():
  summary=json.loads((o/'child/campaign/runs'/CASE/'summary.json').read_text());assert summary['engine_version']=='Gazebo Harmonic (gz-sim 8.10.0)'
  with np.load(precision(o),allow_pickle=False) as z:p[arm]={k:z[k][:9001].copy() for k in FIELDS}
 # The original N is133s; only analysis's following-hold mask is shortened at45.
 p['N']['command_held_after_row'][-1]=False;parity={}
 with np.load(precision(FOLDERS['N']),allow_pickle=False) as original,np.load(precision(N94),allow_pickle=False) as fresh:
  for key in original.files:
   x=original[key][:9001].copy()
   if key=='command_held_after_row':x[-1]=False
   parity[key]=x.dtype==fresh[key].dtype and x.tobytes()==fresh[key].tobytes()
 assert len(parity)==79 and all(parity.values())
 sidecars={};signals={};report=dict(iteration='I-106',new_physical_episodes=0,definitions=d,native_I94_prefix79_exact=parity,arms={});base=p['N'];tt=base['time_s']
 for arm,q in p.items():
  assert np.array_equal(q['time_s'],tt);samevelocity=np.array_equal(q['exact_reference_velocity_m_s'],base['exact_reference_velocity_m_s']);samepath=np.array_equal(q['exact_reference_xy'],base['exact_reference_xy']);assert samevelocity and samepath
  s=side(arm,q);sidecars[arm]=s;speed=np.linalg.norm(q['exact_qvel'][:,:2],axis=1);desired=np.linalg.norm(q['exact_reference_velocity_m_s'],axis=1);gain=q['exact_feedback_gain'];error=q['exact_error'];lqr=-np.einsum('nij,nj->ni',gain,error);np.testing.assert_allclose(lqr,q['exact_lqr_command'],atol=1e-11,rtol=0)
  native=sum(q[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command']);request=native+s['extra']+q['exact_transition_command_delta']+q['exact_heading_command']+q['exact_fade_command_delta'];np.testing.assert_allclose(request,q['exact_requested'],atol=1e-11,rtol=0);np.testing.assert_array_equal(q['exact_applied'],np.clip(q['exact_requested'],-q['exact_input_bounds'],q['exact_input_bounds']))
  dt=np.r_[np.diff(tt),0.];clip=abs(q['exact_requested'])>q['exact_input_bounds']+1e-12;low=heldmask(tt,25,40)&(speed<.001)&(desired>.01);holds=q['command_held_after_row'];lowspans=spans(tt,low);util=abs(q['exact_applied'][:,:3])/q['exact_input_bounds'][:,:3];total=q['exact_estimated_support_loads_N'].sum(axis=1);shares=q['exact_estimated_support_loads_N']/np.maximum(total[:,None],1e-12);both=(shares[:,0]>.05)&(shares[:,1]>.05)
  row=dict(planned_velocity_and_path_exact_N=True,longest_stall_s=max([x['span_s'] for x in lowspans],default=0.),low_motion_spans=lowspans,low_motion_sample_exposure_s=float(dt[low&holds].sum()),whole45_clipped_seconds=float(dt[np.any(clip,axis=1)&holds].sum()),windows={},snapshots=[])
  for label,(lo,hi) in d['windows_s'].items():
   m=mask(tt,lo,hi);hm=heldmask(tt,lo,hi)&holds;row['windows'][label]=dict(actual_speed_m_s=stats(speed[m]),desired_speed_m_s=stats(desired[m]),actual_joint_rate_abs_rad_s=stats(abs(q['exact_qvel'][m,6:9])),feedback_joint_reference_abs_rad_s=stats(abs(q['exact_feedback_reference_qvel'][m,6:9])),joint_rate_error_abs_rad_s=stats(abs(q['exact_qvel'][m,6:9]-q['exact_feedback_reference_qvel'][m,6:9])),minimum_torque_headroom_Nm=np.min(q['exact_input_bounds'][m,:3]-abs(q['exact_applied'][m,:3]),axis=0),maximum_torque_cap_fraction=np.max(util[m],axis=0),clipped_seconds=float(dt[np.any(clip,axis=1)&hm].sum()),native_hold_seconds=float(dt[s['native_hold']&hm].sum()),passed_hold_seconds=float(dt[s['passed_hold']&hm].sum()),both_inferred_shells_loaded_seconds=float(dt[both&hm].sum()),added_posture_peak_deg=float(np.max(s['offset'][m])))
  bodytilt=tilt(q['exact_qpos'][:,3:7]);targettilt=tilt(q['exact_reference_quat'])
  for t in d['snapshots_s']:
   i=int(round(t/.005));assert abs(tt[i]-t)<1e-8;parts={name:-gain[i,:,sl]@error[i,sl] for name,sl in [('position',slice(0,3)),('attitude',slice(3,6)),('joint_position',slice(6,9)),('body_velocity',slice(9,12)),('body_angular_velocity',slice(12,15)),('joint_velocity',slice(15,18))]};parts['joint_reference_part']=gain[i,:,15:18]@q['exact_feedback_reference_qvel'][i,6:9];parts['measured_joint_rate_part']=-gain[i,:,15:18]@q['exact_qvel'][i,6:9]
   row['snapshots'].append(dict(time_s=tt[i],desired_speed_m_s=desired[i],actual_speed_m_s=speed[i],actual_body_velocity_m_s=q['exact_qvel'][i,:3],joint_reference_rad_s=q['exact_feedback_reference_qvel'][i,6:9],joint_actual_rad_s=q['exact_qvel'][i,6:9],new_native_presync=native[i],new_extra_presync=s['extra'][i],new_applied=q['exact_applied'][i],preceding_applied=q['exact_previous_applied'][i] if 'exact_previous_applied' in q else None,torque_bounds_Nm=q['exact_input_bounds'][i,:3],torque_cap_fraction=util[i],inferred_loads_N=q['exact_estimated_support_loads_N'][i],last_solve_true_loads_N=q['truth_patch_loads_N'][i],native_hold=bool(s['native_hold'][i]),passed_hold=bool(s['passed_hold'][i]),body_tilt_deg=bodytilt[i],target_tilt_deg=targettilt[i],added_posture_deg=s['offset'][i],mode=s['mode'][i],estimated_normal=q['exact_estimated_normal'][i],control_normal=s['control'][i],lqr_parts=parts))
  report['arms'][arm]=row;signals[arm]=dict(speed=speed,desired=desired,shaft_actual=q['exact_qvel'][:,6],shaft_ref=q['exact_feedback_reference_qvel'][:,6],util=util.max(axis=1),native=native,extra=s['extra'],applied=q['exact_applied'],hold=s['passed_hold'])
 report['E97_vs_N_at_known29_30']={str(t):dict(extra=sidecars['E97']['extra'][int(round(t/.005))],dependent_native_command_difference=signals['E97']['native'][int(round(t/.005))]-signals['N']['native'][int(round(t/.005))],actual_applied_difference=signals['E97']['applied'][int(round(t/.005))]-signals['N']['applied'][int(round(t/.005))]) for t in [29.,30.]}
 report['interpretation']=['Low actualspeed is real; desiredvelocity/jointrates are not zero.','Unused scalar torqueheadroom is not guaranteed usable translation authority in a two-contact balance configuration.','I94/G95/H99 change normal/posture/loadtransfer, not planned approachspeed; fasterescape at unchanged plan/caps does not isolate purevelocity cause.','I97 conservative pulse begins afterstall; balancefeedback counteracts it. This does not reject larger coordinateddrive or increased approachmomentum.','No fasterapproach/kinetic-energy profile comparison has been performed here. Do not claim higherapproachspeed is disproven or a permanent mechanical jam.','Command/state timing: state precedes newlyemitted input; lastsolvepressure is diagnostic only, not forcecausalpercentages.']
 save(out/'report.json',report)
 import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
 colors=dict(N='black',R94='#9467bd',G95='#ff7f0e',E97='#2ca02c',H99='#1f77b4');fig,axes=plt.subplots(5,1,figsize=(12,13),sharex=True)
 for arm,s in signals.items():axes[0].plot(tt,1000*s['speed'],label=arm,color=colors[arm]);axes[2].plot(tt,s['util'],label=arm,color=colors[arm]);axes[3].step(tt,s['hold'].astype(float)+1.3*list(signals).index(arm),where='post',label=arm,color=colors[arm])
 axes[0].plot(tt,1000*signals['N']['desired'],'--',label='Common desired',color='gray');axes[0].set_ylabel('XY speed(mm/s)')
 axes[1].plot(tt,signals['N']['shaft_ref'],'--',label='N shaft reference',color='gray');axes[1].plot(tt,signals['N']['shaft_actual'],label='N actual',color='black');axes[1].plot(tt,signals['E97']['shaft_actual'],label='E97 actual',color=colors['E97']);axes[1].set_ylabel('Shaft rate(rad/s)')
 axes[2].axhline(1,color='gray',ls='--');axes[2].set_ylabel('Max applied torque / cap')
 axes[3].set_yticks(1.3*np.arange(5)+.5,labels=list(signals));axes[3].set_ylabel('Passed rim hold\nlow=OFF, high=ON')
 axes[4].plot(tt,signals['E97']['extra'][:,0],label='E extra shaft Nm');axes[4].plot(tt,signals['E97']['native'][:,0]-signals['N']['native'][:,0],label='E−N native shaft Nm');axes[4].plot(tt,signals['E97']['applied'][:,0]-signals['N']['applied'][:,0],label='E−N applied shaft Nm');axes[4].set_ylabel('Dependent command\ndifferences(Nm)');axes[4].set_xlabel('Physicaltime(s); newlyemitted command follows state')
 for ax in axes:ax.set_xlim(25,40);ax.axvspan(28.115,38.4,color='gray',alpha=.08);ax.grid(alpha=.2);ax.legend(loc='upper right',ncol=3,fontsize=8)
 fig.suptitle('I106 saved-data gap speed audit; unchanged planned speed, different balance/transfer policies\nN native | R94 moving-hold release | G95 posture | E97 extra torque | H99 coordinated normal',fontsize=12);fig.tight_layout();fig.savefig(out/'gap_speed_audit.png',dpi=130);fig.savefig(out/'gap_speed_audit.pdf');plt.close(fig)
 save(out/'artifact_manifest.json',dict(files={x.name:bind(x) for x in out.iterdir() if x.is_file()}));print(json.dumps(clean({a:dict(stall_s=r['longest_stall_s'],whole_clip_s=r['whole45_clipped_seconds'],at35_4=r['snapshots'][6]) for a,r in report['arms'].items()})))
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('--register',action='store_true');ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
