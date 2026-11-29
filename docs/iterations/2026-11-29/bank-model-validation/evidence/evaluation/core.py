"""I112 primary pure prediction-error arithmetic; analytical four-body COM."""
from pathlib import Path
import importlib.util
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
I90=ROOT/'results/local_balance_response_20261128/evaluation/core.py';I86=ROOT/'results/baseline_recovery_trace_20261128/analysis/core.py';old=module(I90,'i112_i90_frames');com=module(I86,'i112_analytic_fourbody')

def stats(value):
 x=np.asarray(value,float);valid=np.isfinite(x) if x.ndim==1 else np.isfinite(x).all(axis=-1);n=len(x)
 if not valid.all():return dict(rows=n,valid_rows=int(valid.sum()),rms=None,maximum=None,component_mean=None)
 norm=np.linalg.norm(x,axis=-1) if x.ndim>1 else abs(x)
 return dict(rows=n,valid_rows=n,rms=float(np.sqrt(np.mean(norm*norm))),maximum=float(norm.max()),component_mean=np.mean(x,axis=0).tolist())

def dynamic(actual,predicted,rule):
 a,p,e=stats(actual),stats(predicted),stats(np.asarray(predicted)-actual);informative=bool(a['rms'] is not None and a['rms']>rule['rms_floor']);rms_limit=max(rule['rms_floor'],rule['relative_rms']*a['rms']) if a['rms'] is not None else None;max_limit=max(rule['max_floor'],rule['relative_max']*a['maximum']) if a['maximum'] is not None else None;improvement_limit=(1-rule['required_rms_reduction_vs_nochange'])*a['rms'] if a['rms'] is not None else None
 gates=dict(informative_actual_increment=informative,increment_rms_error=bool(e['rms'] is not None and rms_limit is not None and e['rms']<=rms_limit),increment_max_error=bool(e['maximum'] is not None and max_limit is not None and e['maximum']<=max_limit),rms_better_than_nochange=None if not informative else bool(e['rms'] is not None and e['rms']<=improvement_limit))
 return dict(actual_increment=a,predicted_increment=p,error=e,nochange_error=a,rms_error_limit=rms_limit,max_error_limit=max_limit,nochange_improvement_error_limit=improvement_limit,raw_rms_reduction_vs_nochange=None if e['rms'] is None or not a['rms'] else 1-e['rms']/a['rms'],gates=gates)

def rotation_many(q):
 a=np.asarray(q);out=np.full(a.shape[:-1]+(3,3),np.nan)
 for index in np.ndindex(a.shape[:-1]):
  x=a[index]
  if np.isfinite(x).all() and abs(np.linalg.norm(x)-1)<1e-6:out[index]=old.rotation(x)
 return out

def COM_many(q,v,properties):
 q,v=np.asarray(q),np.asarray(v);pos=np.full(q.shape[:-1]+(3,),np.nan);vel=pos.copy()
 for index in np.ndindex(q.shape[:-1]):
  if np.isfinite(q[index]).all() and np.isfinite(v[index]).all():pos[index],vel[index]=com.legacy.com_state(q[index],v[index],properties)
 return pos,vel

def derive(prediction,actual_q,actual_v,properties,dt):
 q=np.asarray(prediction['predicted_qpos']);v=np.asarray(prediction['predicted_qvel']);qa,va=np.asarray(actual_q),np.asarray(actual_v);R,Ractual=rotation_many(q[...,3:7]),rotation_many(qa[...,3:7]);omega=np.einsum('...ij,...j->...i',R,v[...,3:6]);omega_actual=np.einsum('...ij,...j->...i',Ractual,va[...,3:6]);cp,cv=COM_many(q,v,properties);ca,cva=COM_many(qa,va,properties);N,L=q.shape[0],q.shape[1]-1;cv_up=np.full((N,L,3),np.nan)
 for i in range(N):
  for j in range(L):cv_up[i,j]=old.rotation(old.constant_velocity_qpos(qa[i,0],va[i,0],(j+1)*dt)[3:7])[:,2]
 angle=old.angle_degrees
 return dict(root_velocity_actual_increment=va[:,1:,:3]-va[:,:1,:3],root_velocity_predicted_increment=v[:,1:,:3]-va[:,:1,:3],root_velocity_error=v[:,1:,:3]-va[:,1:,:3],COM_velocity_actual_increment=cva[:,1:]-cva[:,:1],COM_velocity_predicted_increment=cv[:,1:]-cva[:,:1],COM_velocity_error=cv[:,1:]-cva[:,1:],world_angular_velocity_actual_increment=omega_actual[:,1:]-omega_actual[:,:1],world_angular_velocity_predicted_increment=omega[:,1:]-omega_actual[:,:1],world_angular_velocity_error=omega[:,1:]-omega_actual[:,1:],up_direction_error_deg=angle(R[:,1:,:,2],Ractual[:,1:,:,2]),constant_rate_up_direction_error_deg=angle(cv_up,Ractual[:,1:,:,2]),root_position_error_m=q[:,1:,:3]-qa[:,1:,:3],COM_position_error_m=cp[:,1:]-ca[:,1:],cross_position_error_m=q[:,1:,1]-qa[:,1:,1],constant_velocity_cross_position_error_m=qa[:,:1,1]+va[:,:1,1]*dt*np.arange(1,L+1)[None,:]-qa[:,1:,1],actual_COM_velocity=cva[:,1:],predicted_COM_velocity=cv[:,1:],actual_COM_position=ca[:,1:],predicted_COM_position=cp[:,1:],actual_world_angular_velocity=omega_actual[:,1:],predicted_world_angular_velocity=omega[:,1:])

def classify(accuracy,informative,integrity):
 if not all(accuracy.values()) or not all(integrity.values()):return 'FAIL'
 return 'PASS' if all(informative.values()) else 'INCONCLUSIVE'

def summarize(signals,rule,integrity,expected_rows):
 n=len(signals['root_velocity_error']);metrics={};accuracy={};informative={};lateral={}
 for key in ['root_velocity','COM_velocity','world_angular_velocity']:
  metric=dynamic(signals[key+'_actual_increment'][:,-1],signals[key+'_predicted_increment'][:,-1],rule['world_angular_velocity' if key=='world_angular_velocity' else 'velocity']);metrics[key]=metric;informative[key]=metric['gates']['informative_actual_increment']
  for name in ['increment_rms_error','increment_max_error']:accuracy[key+'_'+name]=metric['gates'][name]
  if informative[key]:accuracy[key+'_rms_better_than_nochange']=metric['gates']['rms_better_than_nochange']
  if key!='world_angular_velocity':lateral[key]={label:stats(signals[key+'_'+label][:,-1,1]) for label in ['actual_increment','predicted_increment','error']}
 up=stats(signals['up_direction_error_deg'][:,-1]);accuracy['up_direction_rms']=bool(up['rms'] is not None and up['rms']<=rule['up_direction_error_deg']['rms_max']);accuracy['up_direction_max']=bool(up['maximum'] is not None and up['maximum']<=rule['up_direction_error_deg']['maximum_max'])
 interior={};by_node=[]
 for key in ['root_velocity_error','COM_velocity_error','world_angular_velocity_error','up_direction_error_deg','cross_position_error_m','root_position_error_m','COM_position_error_m']:
  x=signals[key];norm=np.linalg.norm(x,axis=-1) if x.ndim==3 else abs(x);interior[key+'_worst_per_start']=stats(np.max(norm,axis=1))
 for j in range(signals['root_velocity_error'].shape[1]):by_node.append(dict(elapsed_s=(j+1)*.005,**{key:stats(signals[key][:,j]) for key in ['root_velocity_error','COM_velocity_error','world_angular_velocity_error','up_direction_error_deg','cross_position_error_m']}))
 interior['by_elapsed_node']=by_node
 return dict(rows=n,expected_rows=expected_rows,coverage_complete=bool(n==expected_rows),integrity=integrity,**metrics,up_direction_error_deg=up,constant_rate_up_direction_error_deg=stats(signals['constant_rate_up_direction_error_deg'][:,-1]),root_position_error_m=stats(signals['root_position_error_m'][:,-1]),COM_position_error_m=stats(signals['COM_position_error_m'][:,-1]),cross_position_error_m=stats(signals['cross_position_error_m'][:,-1]),constant_velocity_cross_position_error_m=stats(signals['constant_velocity_cross_position_error_m'][:,-1]),lateral_Y=lateral,interior=interior,accuracy_gates=accuracy,informativeness=informative,status=classify(accuracy,informative,integrity))
