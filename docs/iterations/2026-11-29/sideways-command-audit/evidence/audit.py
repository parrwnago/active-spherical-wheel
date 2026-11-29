"""I98 existing-data signed straight-path drive/force audit; no dynamics replay.

Kinematic velocity columns are not force effects. Contact force*dt sums are
sampled force integrals, not exact solver impulse records or causal shares.
"""
from pathlib import Path
from datetime import datetime,timezone
from types import SimpleNamespace
from unittest.mock import patch
import argparse,csv,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
I95=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02'
I91=ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/straight_m100_N'
CASE='straight_m100_N';SUPPORTS=['shell_A','shell_B','belt_A','belt_B'];TAGS=['shell_A_smooth','shell_B_smooth','belt_A_smooth','belt_B_smooth','shell_A_rim','shell_B_rim','body']
WINDOWS={'whole':[20.,24.],'reference_cluster_holds':[20.430,20.590],'transfer_holds':[20.590,21.],'later':[21.,24.]}
SNAPSHOTS=[20.,20.430,20.585,20.590,20.615,20.800,21.,22.400,24.]
REG=HERE/'registered_stage02/registration.json'


def binding(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def clean(v):
 if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
 if isinstance(v,(list,tuple)):return [clean(x) for x in v]
 if isinstance(v,np.ndarray):return clean(v.tolist())
 if isinstance(v,np.generic):return clean(v.item())
 if isinstance(v,float) and not np.isfinite(v):return None
 return v
def save(p,v):
 with p.open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def inputs():
 out={}
 for key in ['N','R']:
  outer=I95/f'straight_m100_{key}';inner=outer/'child/campaign/runs'/CASE
  out[key]=dict(precision=inner/'precision.npz',provenance=inner/'provenance.json',config=inner/'source_snapshot/config/model.yaml',substeps=outer/'substeps.npz',artifact_manifest=outer/'artifact_manifest.json',outcome=outer/'outcome.json')
  out[key]['model']=Path(json.loads(out[key]['provenance'].read_text())['models']['mirror_xml'])
 out['I91']=dict(precision=I91/'child/campaign/runs'/CASE/'precision.npz')
 return out
def sources():
 paths=[Path(__file__),HERE/'test_arithmetic.py',ROOT/'src/spherical_wheel/contact_sensing.py',ROOT/'src/spherical_wheel/experiments.py',ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'src/spherical_wheel/contact_kinematics.py',ROOT/'gazebo/plugin/SphericalWheelBridge.cc',ROOT/'results/causal_replay_20261126/substep_trace.py']
 return {str(p.relative_to(ROOT)):binding(p) for p in paths}
def register():
 REG.parent.mkdir(exist_ok=False)
 save(REG,dict(iteration='I-98',utc=datetime.now(timezone.utc).isoformat(),source=sources(),inputs={str(p.relative_to(ROOT)):binding(p) for case in inputs().values() for p in case.values()},numeric_arrays_read=False,schema_only_inspection='NPZ headers/names/shapes/dtypes and source/metadata inspected; no numeric values reduced.',windows_s=WINDOWS,snapshots_s=SNAPSHOTS,
  axes='Fixed forward=[cos113,sin113], left=[-sin113,cos113]; positive cross means left of original straight. Outward uses sign of current cross-position error, separately labelled.',
  timing='Control state/newcommand at t precedes hold[t,t+.005). Force windows use control_start_time_s in [lo,hi), including20.585 largestpulse entirehold. Each substep force is AFTER completed1ms solve; held_input belongs to that solve.',
  kinematics='Raw mirror model mj_kinematics+mj_comPos+mj_jac only. Stateless SupportLocator from saved observer force/moment. Reproduce native stacked unweighted scaled LS. Minus contact drive-column times velocity is compatible root velocity, not force/torque effect. Keep each record before weighted summaries. Include measured base rotation and previous applied belt speed for no-slip consistency.',
  force='All raw contact rows, every admitted/rejected tag, preserved. Normal=F dot nunit; tangent=F-normal*n. Keep zero-normal nonzero-tangent rows. Signed/positive/negative worldcross sampledforce*1ms by shell/rim/belt/body; no causal fractions or exact solver impulse claim.',
  lqr='StoredK/error: jointreference=K[:,15:18]vref_joint, measuredjoint=-K[:,15:18]qvel_joint, other=-K[:,:15]error[:15]. Sum reproduces recordedLQR. Only belt rows carry speed units and may be mapped through belt kinematic columns; motor torque rows never mapped directly to XYvelocity.',
  scope='Previously completed Gazebo/DARTI95straightN/R45s, originalI91straight−1N. Pure saved-data audit; no simulation/controller/observer/preview update or terrain oracle. No final/default acceptance claim.'))
 for p in [Path(__file__),HERE/'test_arithmetic.py']:shutil.copy2(p,REG.parent/p.name)
 print(json.dumps(dict(registration=str(REG),**binding(REG))))
def axes():
 a=np.deg2rad(113.);return np.array([np.cos(a),np.sin(a)]),np.array([-np.sin(a),np.cos(a)])
def integral(values,dt=.001):
 x=np.asarray(values,float);return dict(net_Ns=float(x.sum()*dt),positive_Ns=float(np.maximum(x,0).sum()*dt),negative_Ns=float(np.minimum(x,0).sum()*dt),absolute_Ns=float(abs(x).sum()*dt))
def force_parts(rows):
 rows=np.asarray(rows,float);n=rows[:,4:7];n=n/np.maximum(np.linalg.norm(n,axis=1)[:,None],1e-12);f=rows[:,7:10];fn=np.sum(f*n,axis=1);return fn,n*fn[:,None],f-n*fn[:,None]
def stats(v):
 x=np.asarray(v,float);return dict(min=float(x.min()),max=float(x.max()),rms=float(np.sqrt(np.mean(x*x))))
def rotation(q):
 w,x,y,z=q/np.linalg.norm(q);return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def rowmap(mj,model,data,pos,body,beltgeom=None):
 jac=np.zeros((3,model.nv));mj.mj_jac(model,data,jac,None,pos,int(body));J=np.zeros((2,5));J[:,:3]=jac[:2,6:9]
 if beltgeom is not None:J[:,3+(0 if 'belt_A' in mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM,beltgeom) else 1)]=data.geom_xmat[beltgeom].reshape(3,3)[:2,1]
 return J,jac[:2,3:6]
def setstate(mj,model,data,q,v):
 data.qpos[:]=q;data.qvel[:]=v;mj.mj_kinematics(model,data);mj.mj_comPos(model,data)
def selected(t,lo,hi,inclusive=True):return (t>=lo-1e-8)&(t<=hi+1e-8 if inclusive else t<hi-1e-8)
def load(path):
 with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def analyze_case(name,paths,out,mj):
 import yaml
 from spherical_wheel.contact_sensing import SupportLocator
 from spherical_wheel.experiments import rolling_feedforward_records
 p=load(paths['precision']);t=p['time_s'];chosen=np.flatnonzero(selected(t,20.,24.));forward,left=axes();config=yaml.safe_load(paths['config'].read_text())
 model=mj.MjModel.from_xml_path(str(paths['model']));data=mj.MjData(model);fork=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'fork');radius=config['geometry']['sphere_radius_m'];weight=model.body_subtreemass[fork]*abs(config['simulation']['gravity_m_s2'][2]);locator=SupportLocator(model,fork,radius,config['contact']['friction'][0],.05*weight);plant=SimpleNamespace(model=model,data=data)
 rows=[];full=[];allocation_errors=[];load_errors=[];lqr_errors=[]
 for i in chosen:
  q,v=p['exact_qpos'][i],p['exact_qvel'][i];setstate(mj,model,data,q,v)
  records=locator.records(data,p['exact_observer_wrench'][i,:3],p['exact_observer_wrench'][i,3:]);loads=np.array([sum(r['normal_force'] for r in records if r['name'].startswith(s)) for s in SUPPORTS]);load_errors.append(np.max(abs(loads-p['exact_estimated_support_loads_N'][i])))
  raw=p['exact_allocation_drive_reference'][i];used=np.r_[p['exact_feedback_reference_qvel'][i,6:9],p['exact_rolling_feedforward'][i,3:]];observed=np.r_[v[6:9],p['exact_previous_applied'][i,3:]]
  refv,ff=rolling_feedforward_records(plant,records,p['exact_reference_velocity_m_s'][i]);reconstructed=np.r_[refv[6:9],ff[3:]]
  allocation_errors.append(float(np.max(abs(reconstructed-raw))))
  K,e=p['exact_feedback_gain'][i],p['exact_error'][i];ref=K[:,15:18]@used[:3];measured=-K[:,15:18]@v[6:9];other=-K[:,:15]@e[:15];lqr_errors.append(float(np.max(abs(ref+measured+other-p['exact_lqr_command'][i]))))
  recrows=[];weights=[]
  for record in records:
   J,A=rowmap(mj,model,data,record['pos'],record['body'],record['geom'] if record['name'].startswith('belt') else None)
   rawcross=(-J*raw[None,:]).T@left;usedcross=(-J*used[None,:]).T@left;observedcross=(-J*observed[None,:]).T@left;basecross=float((-A@v[3:6])@left)
   recrows.append(dict(name=record['name'],load_N=record['normal_force'],pos_m=record['pos'],J_xy=J,raw_reference_root_cross_each_m_s=rawcross,used_reference_root_cross_each_m_s=usedcross,measured_drive_root_cross_each_m_s=observedcross,base_rotation_root_cross_m_s=basecross,full_measured_no_slip_root_cross_m_s=observedcross.sum()+basecross,
    new_belt_command_root_cross_m_s=float((-J[:,3:]@p['exact_applied'][i,3:])@left),previous_belt_root_cross_m_s=float((-J[:,3:]@observed[3:])@left)))
   weights.append(record['normal_force'])
  weights=np.asarray(weights);weights=weights/weights.sum() if weights.sum()>0 else weights
  def avg(key,shape=()):return sum((w*np.asarray(r[key]) for w,r in zip(weights,recrows)),np.zeros(shape)) if len(weights) else np.full(shape,np.nan)
  actualcross=float(v[:2]@left);cross=float((q[:2]-p['exact_reference_xy'][i])@left);sign=np.sign(cross) if abs(cross)>1e-6 else 0.
  d=dict(time_s=t[i],cross_error_m=cross,actual_root_cross_m_s=actualcross,desired_body_cross_m_s=float(p['exact_reference_velocity_m_s'][i]@left),raw_reference_joint_rad_s=raw[:3],used_reference_joint_rad_s=used[:3],actual_joint_rad_s=v[6:9],raw_reference_root_cross_each_m_s=avg('raw_reference_root_cross_each_m_s',(5,)),used_reference_root_cross_each_m_s=avg('used_reference_root_cross_each_m_s',(5,)),measured_drive_root_cross_each_m_s=avg('measured_drive_root_cross_each_m_s',(5,)),full_measured_no_slip_root_cross_m_s=float(avg('full_measured_no_slip_root_cross_m_s')),new_belt_command_root_cross_m_s=float(avg('new_belt_command_root_cross_m_s')),previous_belt_root_cross_m_s=float(avg('previous_belt_root_cross_m_s')),records=recrows,lqr_joint_reference_command=ref,lqr_measured_joint_command=measured,lqr_other_error_command=other,raw_native_same_state_jointreference_command=ref+K[:,15:18]@(raw[:3]-used[:3]),requested=p['exact_requested'][i],applied=p['exact_applied'][i],previous_applied=p['exact_previous_applied'][i],truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=loads,outward_sign_from_current_cross_error=sign)
  full.append(d);rows.append(dict(time_s=t[i],cross_error_m=cross,root_cross_m_s=actualcross,desired_cross_m_s=d['desired_body_cross_m_s'],raw_ref_cross_sum_m_s=np.sum(d['raw_reference_root_cross_each_m_s']),used_ref_cross_sum_m_s=np.sum(d['used_reference_root_cross_each_m_s']),shaft_reference_cross_m_s=d['raw_reference_root_cross_each_m_s'][0],shellA_reference_cross_m_s=d['raw_reference_root_cross_each_m_s'][1],shellB_reference_cross_m_s=d['raw_reference_root_cross_each_m_s'][2],beltA_reference_cross_m_s=d['raw_reference_root_cross_each_m_s'][3],beltB_reference_cross_m_s=d['raw_reference_root_cross_each_m_s'][4],measured_no_slip_cross_m_s=d['full_measured_no_slip_root_cross_m_s'],new_belt_cross_m_s=d['new_belt_command_root_cross_m_s'],previous_belt_cross_m_s=d['previous_belt_root_cross_m_s'],lqr_ref_shellB_Nm=ref[2],lqr_measured_shellB_Nm=measured[2],lqr_other_shellB_Nm=other[2]))
 force=load(paths['substeps']);assert len(force['time_s'])==4000 and np.all(force['hold_completed']);assert np.array_equal(force['substep_index'],np.tile(np.arange(1,6),800));bridge=force['bridge_state'];before=force['bridge_state_before'];offsets=force['contact_offsets'];rawcontacts=force['contact_rows'];force_summaries={};contact_snapshots=[];forcecsv=[]
 # Reconstruct physical-contact material velocity at every saved1ms solve.
 contacts_by_solve=[]
 for k,s in enumerate(bridge):
  R=rotation(s[5:9]);q=np.r_[s[2:5],s[5:9],s[15:18]];v=np.r_[s[9:12],R.T@s[12:15],s[18:21]];setstate(mj,model,data,q,v);rr=rawcontacts[offsets[k]:offsets[k+1]];fn,normalpart,tangent=force_parts(rr);items=[]
  for j,r in enumerate(rr):
   tag=int(r[0]);family=SUPPORTS[tag] if tag<4 else ('shell_A' if tag==4 else 'shell_B' if tag==5 else 'body');geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,family+'_smooth') if tag<6 else -1
   J,A=rowmap(mj,model,data,r[1:4],model.geom_bodyid[geom] if geom>=0 else fork,geom if family.startswith('belt') else None)
   held=force['held_input'][k];beltcross=float((-J[:,3:]@held[3:])@left);shellcross=float((-J[:,:3]@v[6:9])@left);basecross=float((-A@v[3:6])@left)
   items.append(dict(tag=tag,admitted=bool(r[12]>=.5),normal_N=float(fn[j]),force_cross_N=float(r[7:9]@left),normal_cross_N=float(normalpart[j,:2]@left),tangent_cross_N=float(tangent[j,:2]@left),force_norm_N=float(np.linalg.norm(r[7:10])),zero_normal_nonzero_tangent=bool(abs(fn[j])<=1e-9 and np.linalg.norm(tangent[j])>1e-9),belt_material_compatible_root_cross_m_s=beltcross,joint_material_compatible_root_cross_m_s=shellcross,base_material_compatible_root_cross_m_s=basecross,actual_root_cross_m_s=float(s[9:11]@left),held_belt_speed_m_s=held[3:].copy()))
  contacts_by_solve.append(items)
  forcecsv.append(dict(time_s=force['time_s'][k],hold_start_s=force['control_start_time_s'][k],root_cross_m_s=float(s[9:11]@left),shell_force_cross_N=sum(x['force_cross_N'] for x in items if x['tag'] in [0,1,4,5] and x['admitted']),belt_force_cross_N=sum(x['force_cross_N'] for x in items if x['tag'] in [2,3] and x['admitted']),body_force_cross_N=sum(x['force_cross_N'] for x in items if x['tag']==6 and x['admitted']),zero_normal_tangent_force_cross_N=sum(x['force_cross_N'] for x in items if x['zero_normal_nonzero_tangent']),belt_held_overlap_force_N=sum(x['force_norm_N'] for x in items if x['tag'] in [2,3] and abs(x['held_belt_speed_m_s'][x['tag']-2])>1e-9 and x['force_norm_N']>1e-9)))
 for window,(lo,hi) in WINDOWS.items():
  mask=selected(force['control_start_time_s'],lo,hi,False);ids=np.flatnonzero(mask);summary={}
  for tag in range(7):
   summary[TAGS[tag]]={}
   for admission in ['all','admitted','rejected','zero_normal_nonzero_tangent']:
    chosenitems=[x for k in ids for x in contacts_by_solve[k] if x['tag']==tag and (admission=='all' or admission=='admitted' and x['admitted'] or admission=='rejected' and not x['admitted'] or admission=='zero_normal_nonzero_tangent' and x['zero_normal_nonzero_tangent'])]
    vals=np.array([x['force_cross_N'] for x in chosenitems]);entry=dict(rows=len(chosenitems),cross_force_sample_integral=integral(vals),normal_cross_sample_integral=integral([x['normal_cross_N'] for x in chosenitems]),tangent_cross_sample_integral=integral([x['tangent_cross_N'] for x in chosenitems]))
    loaded=[x for x in chosenitems if x['force_norm_N']>1e-9];overlap=[x for x in loaded if tag in [2,3] and abs(x['held_belt_speed_m_s'][tag-2])>1e-9]
    entry.update(nonzero_force_rows=len(loaded),nonzero_belt_command_and_force_rows=len(overlap),belt_compatible_root_cross_m_s=stats([x['belt_material_compatible_root_cross_m_s'] for x in overlap]) if overlap else None)
    summary[TAGS[tag]][admission]=entry
  solvebefore=before[ids[0]];solveafter=bridge[ids[-1]]
  force_summaries[window]=dict(hold_start_window_s=[lo,hi],first_end_solve_s=force['time_s'][ids[0]],last_end_solve_s=force['time_s'][ids[-1]],solves=len(ids),body_root_velocity_change_cross_m_s=float((solveafter[9:11]-solvebefore[9:11])@left),tags=summary)
  stateids=np.flatnonzero(selected(t,lo,hi));relevant=[full[np.where(chosen==i)[0][0]] for i in stateids]
  force_summaries[window]['control_summary']=dict(desired_cross_m_s=stats([r['desired_body_cross_m_s'] for r in relevant]),actual_cross_m_s=stats([r['actual_root_cross_m_s'] for r in relevant]),raw_reference_individual_cross_extrema_m_s={s:stats([r['raw_reference_root_cross_each_m_s'][j] for r in relevant]) for j,s in enumerate(['shaft',*SUPPORTS])},raw_reference_sum_cross_m_s=stats([sum(r['raw_reference_root_cross_each_m_s']) for r in relevant]),new_belt_command_cross_m_s=stats([r['new_belt_command_root_cross_m_s'] for r in relevant]),lqr_jointreference_command_peak_abs=np.max(abs(np.array([r['lqr_joint_reference_command'] for r in relevant])),axis=0))
 snapshots=[]
 for at in SNAPSHOTS:
  snapshots.append(full[int(round((at-20.)/.005))]);k=int(np.argmin(abs(force['time_s']-at)))
  if abs(force['time_s'][k]-at)<1e-8:contact_snapshots.append(dict(time_s=force['time_s'][k],hold_start_s=force['control_start_time_s'][k],contacts=contacts_by_solve[k]))
 save(out/f'{name}_control_rows.json',full)
 for filename,rr in [(f'{name}_control.csv',rows),(f'{name}_force.csv',forcecsv)]:
  with (out/filename).open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rr[0]));w.writeheader();w.writerows(rr)
 return dict(reconstruction=dict(inferred_load_max_abs_N=max(load_errors),rolling_reference_max_abs=max(allocation_errors),lqr_command_closure_max_abs=max(lqr_errors),static_kinematics_only=True),windows=force_summaries,snapshots=snapshots,physical_contact_snapshots=contact_snapshots),rows,forcecsv

def run():
 reg=json.loads(REG.read_text());assert reg['source']==sources()
 for name,expected in reg['inputs'].items():assert binding(ROOT/name)==expected,name
 out=HERE/'completed_stage01';out.mkdir(exist_ok=False);save(out/'registered_before_arrays.json',dict(registration=binding(REG),source=sources(),inputs=reg['inputs'],scope='New reductions of registered existing-data windows; no dynamics.'))
 import mujoco as mj
 def forbidden(*a,**k):raise AssertionError('No dynamics or contact-solver replay allowed')
 ps=inputs();native=load(ps['N']['precision']);original=load(ps['I91']['precision']);parity={k:np.array_equal(native[k],original[k],equal_nan=True) for k in native};assert len(parity)==79 and all(parity.values())
 results={};curves={}
 with patch.object(mj,'mj_step',forbidden),patch.object(mj,'mj_step1',forbidden),patch.object(mj,'mj_step2',forbidden),patch.object(mj,'mj_forward',forbidden):
  for key in ['N','R']:results[key],controls,forces=analyze_case(key,ps[key],out,mj);curves[key]=(controls,forces)
 save(out/'report.json',dict(iteration='I-98',native_I95_I91_all79_exact=parity,axes=dict(forward=axes()[0],left=axes()[1]),cases=results,limitations='Requested motor torques are not XY velocities. Material-compatible root velocity assumes no slip at each selected point. Sampled force*dt sums are contact diagnostics, not exact solver impulses or independent actuator causal shares. N/R alter multiple future physical contacts through their histories.'))
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 fig,ax=plt.subplots(4,2,figsize=(15,12),sharex=True,constrained_layout=True)
 for col,(key,(cc,ff)) in enumerate(curves.items()):
  t=np.array([r['time_s'] for r in cc]);tf=np.array([r['time_s'] for r in ff]);ax[0,col].plot(t,[1000*r['cross_error_m'] for r in cc],label='signed cross error');ax[0,col].set(title=f'{key}: fixed original-path cross direction',ylabel='mm');ax[0,col].legend()
  for k,label in [('root_cross_m_s','actual root'),('raw_ref_cross_sum_m_s','summed rolling reference'),('shaft_reference_cross_m_s','shaft reference'),('shellA_reference_cross_m_s','shell A reference'),('shellB_reference_cross_m_s','shell B reference'),('new_belt_cross_m_s','new belt command / inferred contact')]:ax[1,col].plot(t,[r[k] for r in cc],label=label)
  ax[1,col].set(ylabel='kinematic cross m/s');ax[1,col].legend(fontsize=7)
  for k,label in [('lqr_ref_shellB_Nm','joint-reference term'),('lqr_measured_shellB_Nm','measured joint term'),('lqr_other_shellB_Nm','other state/error terms')]:ax[2,col].plot(t,[r[k] for r in cc],label=label)
  ax[2,col].set(ylabel='shell B torque term N m');ax[2,col].legend(fontsize=8)
  for k,label in [('shell_force_cross_N','all admitted shell/rim'),('belt_force_cross_N','all admitted belt'),('zero_normal_tangent_force_cross_N','zero-normal nonzero-tangent')]:ax[3,col].plot(tf,np.cumsum([r[k] for r in ff])*.001,label=label)
  ax[3,col].set(ylabel='sampled cross force integral N s',xlabel='physical time s');ax[3,col].legend(fontsize=8)
 for a in ax.flat:a.grid(alpha=.25);a.axvspan(20.430,20.590,color='gold',alpha=.12)
 fig.suptitle('I-98 saved-data audit: signed drive kinematics and contact forces; no actuator causal shares');fig.savefig(out/'sideways_audit.png',dpi=150);fig.savefig(out/'sideways_audit.pdf');plt.close(fig)
 for name,expected in reg['inputs'].items():assert binding(ROOT/name)==expected
 assert reg['source']==sources()
 save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
 print(json.dumps(clean({k:v['reconstruction'] for k,v in results.items()})))

if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--register-only',action='store_true');args=parser.parse_args();register() if args.register_only else run()
