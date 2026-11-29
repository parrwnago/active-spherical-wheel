"""I92 offline gap/stall diagnostic for the eight +0.9 frame at35.4s.
No stepping, force solver, observer/controller calls, or new physics.
"""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import mujoco,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=ROOT/'results/baseline_trajectory_suite_20261128'
CASE='eight_p090_N'
OUTER=BASE/'campaign/runs'/CASE
INNER=OUTER/'child/campaign/runs'/CASE
PRECISION=INNER/'precision.npz';ROLLOUT=INNER/'rollout.npz';PROVENANCE=INNER/'provenance.json'
NAMES=('shell_A','shell_B','belt_A','belt_B')


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
 if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
 if isinstance(v,(list,tuple)):return [clean(x) for x in v]
 if isinstance(v,np.ndarray):return clean(v.tolist())
 if isinstance(v,np.generic):return clean(v.item())
 if isinstance(v,float) and not np.isfinite(v):return None
 return v

def save(p,v):
 with p.open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')

def spans(t,mask):
 ids=np.flatnonzero(mask);result=[]
 if not len(ids):return result
 starts=np.r_[0,np.flatnonzero(np.diff(ids)!=1)+1];ends=np.r_[starts[1:]-1,len(ids)-1]
 for a,b in zip(starts,ends):
  ia,ib=ids[a],ids[b]
  if t[ib]-t[ia]>=.5-1e-8:result.append(dict(start_s=t[ia],end_s=t[ib],duration_s=t[ib]-t[ia]))
 return result

def main():
 seal=BASE/'campaign/outputs_sealed.json';sealed=json.loads(seal.read_text())
 prov=json.loads(PROVENANCE.read_text());modelpath=Path(prov['models']['mirror_xml'])
 configpath=modelpath.parent/'model_config.json';cfg=json.loads(configpath.read_text());radius=cfg['geometry']['sphere_radius_m'];gap=cfg['geometry']['equatorial_gap_half_m']
 out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
 for p in [PRECISION,ROLLOUT,PROVENANCE]:assert binding(p)==sealed['files'][str(p.relative_to(BASE))]
 inputs=[PRECISION,ROLLOUT,PROVENANCE,modelpath,configpath,seal]
 save(out/'registered_before_arrays.json',dict(iteration='I-92',utc=datetime.now(timezone.utc).isoformat(),question='Is eight+.9 lowmotion at35.4s a gap/rim configuration or other observedcontrol limitation?',window_s=[25.,45.],frame_s=35.4,comparisons=[25,28,30,32,34,35.4,36,38,40,42,45,50,55,60],source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},dynamics='Kinematics/Jacobians only; no dynamics solve or integration.',descriptive_lowmotion=dict(actual_speed_below_m_s=.001,desired_speed_above_m_s=.01,minspan_s=.5),not_a_causal_counterfactual=True))
 with np.load(PRECISION,allow_pickle=False) as z:r={k:z[k].copy() for k in z.files}
 with np.load(ROLLOUT,allow_pickle=False) as z:log={k:z[k].copy() for k in ['time_s','ground_normal','contact_force_N','contact_moment_Nm','slip_speed_m_s','contact_velocity_residual_rms_m_s','estimated_friction']}
 t=r['time_s'];n=len(t);speed=np.linalg.norm(r['exact_qvel'][:,:2],axis=1);desired=np.linalg.norm(r['exact_reference_velocity_m_s'],axis=1)
 model=mujoco.MjModel.from_xml_path(str(modelpath));data=mujoco.MjData(model)
 fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork');carrier=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'carrier')
 body=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,x) for x in ('shell_A','shell_B','carrier','carrier')]
 geom=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,x) for x in NAMES]
 window=np.flatnonzero((t>=25.-1e-8)&(t<=60.+1e-8));extra={k:[] for k in ['time_s','ideal_ground_local_x_m','ideal_estimate_local_x_m','truth_local_x_m','estimated_local_x_m','truth_condition','truth_sigma_min','estimated_condition','estimated_sigma_min','truth_drive_rows','estimated_drive_rows','axis_world']}
 scale=np.array([5.,5.,5.,.3,.3])
 for i in window:
  data.qpos[:]=r['exact_qpos'][i];data.qvel[:]=r['exact_qvel'][i];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
  axis=data.xmat[carrier].reshape(3,3)[:,0];centre=data.xpos[fork].copy();truthload=r['truth_patch_loads_N'][i];estload=r['exact_estimated_support_loads_N'][i]
  truthp=r['truth_patch_points_m'][i];estp=r['exact_estimated_contact_point_m'][i];truthx=np.array([(p-centre)@axis for p in truthp]);estx=(estp-centre)@axis
  fields={}
  for label,loads,points in [('truth',truthload,truthp),('estimated',estload,np.tile(estp,(4,1)))]:
   row=np.zeros((2,5));tot=loads.sum()
   for j,load in enumerate(loads):
    if load<=1e-9 or not np.isfinite(points[j]).all():continue
    J=np.zeros((3,model.nv));mujoco.mj_jac(model,data,J,None,points[j],int(body[j]));local=np.zeros((2,5));local[:,:3]=J[:2,6:9]
    if j>=2:local[:,j+1]=data.geom_xmat[geom[j]].reshape(3,3)[:2,1]
    row+=load*local/max(tot,1e-12)
   s=np.linalg.svd(row*scale,compute_uv=False);fields[label+'_condition']=float(s[0]/s[-1]) if s[-1]>1e-15 else np.inf;fields[label+'_sigma_min']=s[-1];fields[label+'_drive_rows']=row
  extra['time_s'].append(t[i]);extra['ideal_ground_local_x_m'].append(-radius*axis@log['ground_normal'][i]);extra['ideal_estimate_local_x_m'].append(-radius*axis@r['exact_estimated_normal'][i]);extra['truth_local_x_m'].append(truthx);extra['estimated_local_x_m'].append(estx);extra['axis_world'].append(axis.copy())
  for k,v in fields.items():extra[k].append(v)
 extra={k:np.asarray(v) for k,v in extra.items()}
 np.savez_compressed(out/'kinematic_diagnostics.npz',**extra)
 samples=[]
 for target in [25,28,30,32,34,35.4,36,38,40,42,45,50,55,60]:
  i=int(np.argmin(abs(t-target)));j=int(np.argmin(abs(extra['time_s']-target)))
  samples.append(dict(time_s=t[i],xy=r['exact_qpos'][i,:2],reference_xy=r['exact_reference_xy'][i],speed_m_s=speed[i],desired_speed_m_s=desired[i],actual_body_velocity_m_s=r['exact_qvel'][i,:3],desired_velocity_m_s=r['exact_reference_velocity_m_s'][i],joint_angles_rad=r['exact_qpos'][i,7:10],joint_rates_rad_s=r['exact_qvel'][i,6:9],joint_rate_reference_rad_s=r['exact_reference_qvel'][i,6:9],feedback_joint_rate_reference_rad_s=r['exact_feedback_reference_qvel'][i,6:9],preceding_applied=r['exact_previous_applied'][i],new_requested_after_state=r['exact_requested'][i],new_applied_after_state=r['exact_applied'][i],LQR=r['exact_lqr_command'][i],support=r['exact_support_command'][i],rolling=r['exact_rolling_feedforward'][i],preparation=r['exact_transition_command_delta'][i],clip_delta=r['exact_clipping_command_delta'][i],sync_weights=r['exact_sync_weights'][i],normal=r['exact_estimated_normal'][i],truth_loads_N=r['truth_patch_loads_N'][i],inferred_loads_N=r['exact_estimated_support_loads_N'][i],truth_counts=r['truth_patch_contact_counts'][i],truth_local_x_m=extra['truth_local_x_m'][j],inferred_local_x_m=extra['estimated_local_x_m'][j],ideal_ground_local_x_m=extra['ideal_ground_local_x_m'][j],ideal_inferred_local_x_m=extra['ideal_estimate_local_x_m'][j],gap_half_width_m=gap,truth_condition=extra['truth_condition'][j],estimated_condition=extra['estimated_condition'][j],truth_sigma_min=extra['truth_sigma_min'][j],estimated_sigma_min=extra['estimated_sigma_min'][j],point_discrepancy_m=float(np.linalg.norm(r['truth_equivalent_point_m'][i]-r['exact_estimated_contact_point_m'][i])),slip_speed_m_s=log['slip_speed_m_s'][i],rolling_residual_rms_m_s=log['contact_velocity_residual_rms_m_s'][i],effective_phase=r['exact_effective_phase_rad'][i]))
 low=(speed<.001)&(desired>.01)&(t>=25)&(t<=45)
 report=dict(iteration='I-92',case=CASE,frame_s=35.4,gap_half_width_m=gap,samples=samples,low_motion_spans=spans(t,low),source_engine='Recorded Gazebo/DART, private MuJoCo kinematics only',rolling_matrix='WorldXY normalised-drive authority from weighted pressurepoints, not torque controllability or no-slip guarantee.',limits='Truth points/family loads sampled endsolve at5ms; inferred records equivalentpoint. Local-x proximity to rim suggestsgeometry but does not establish mechanical wedging or unique force cause. New command row acts after the recorded state.')
 save(out/'report.json',report)
 m=(t>=25)&(t<=45);fig,ax=plt.subplots(5,1,figsize=(12,13),sharex=True)
 ax[0].plot(t[m],speed[m]*1000,label='actual XY');ax[0].plot(t[m],desired[m]*1000,label='desired XY');ax[0].set_ylabel('mm/s')
 for j,name in enumerate(NAMES):ax[1].plot(t[m],r['truth_patch_loads_N'][m,j],label='truth '+name);ax[1].plot(t[m],r['exact_estimated_support_loads_N'][m,j],ls=':',label='inferred '+name)
 ax[1].set_ylabel('normal load N');em=(extra['time_s']>=25)&(extra['time_s']<=45)
 ax[2].plot(extra['time_s'][em],extra['ideal_ground_local_x_m'][em]*1000,label='ideal support localx using groundnormal');ax[2].plot(extra['time_s'][em],extra['ideal_estimate_local_x_m'][em]*1000,label='using inferrednormal',ls=':')
 for j,name in enumerate(NAMES):ax[2].plot(extra['time_s'][em],extra['truth_local_x_m'][em,j]*1000,label='pressure '+name,alpha=.65)
 ax[2].axhline(gap*1000,color='k',ls='--');ax[2].axhline(-gap*1000,color='k',ls='--');ax[2].set_ylabel('carrier x mm')
 for j,name in enumerate(['shaft','shellA','shellB']):ax[3].plot(t[m],r['exact_applied'][m,j],label=name)
 ax[3].set_ylabel('applied torque Nm');ax[4].semilogy(extra['time_s'][em],extra['truth_condition'][em],label='pressurepoints');ax[4].semilogy(extra['time_s'][em],extra['estimated_condition'][em],label='equivalentinferredpoint');ax[4].set_ylabel('rolling map condition');ax[4].set_xlabel('recorded physical time s')
 for a in ax:a.axvline(35.4,color='gray',ls='--');a.grid(alpha=.25);a.legend(fontsize=7,ncol=3);a.set_xlim(25,45)
 fig.suptitle('I92 eight +0.9: user-observed lowmotion near35.4s; no new physics');fig.tight_layout(rect=(0,0,1,.97));fig.savefig(out/'gap_diagnostic.png',dpi=150);fig.savefig(out/'gap_diagnostic.pdf');plt.close(fig)
 save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in out.iterdir() if p.is_file()}))
 print(json.dumps(clean(dict(output=str(out.relative_to(ROOT)),low_motion_spans=report['low_motion_spans'],sample35=samples[5])),indent=2))

if __name__=='__main__':main()
