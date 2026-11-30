"""I113 independent route, quaternion/vector and finite-segment arithmetic."""
import numpy as np

def known_reference(times,route_id,terrain_id):
 t=np.asarray(times,float);T={'straight':21.5,'s':45.,'eight':128.}[route_id];elapsed=np.clip(t-1.,0.,T);r=elapsed/T
 if route_id=='straight':
  ramp=1.5;speed=.06;low=elapsed<ramp;high=elapsed>T-ramp;at=np.where(high,(T-elapsed)/ramp,elapsed/ramp)
  q=np.where(low,speed*ramp*(at**3-.5*at**4),np.where(high,1.2-speed*ramp*(at**3-.5*at**4),speed*(elapsed-ramp/2)))
  v=np.where(low|high,speed*at*at*(3.-2.*at),speed);a=np.where(low,6*speed*at*(1-at)/ramp,np.where(high,-6*speed*at*(1-at)/ramp,0.))
  local=np.column_stack([q,np.zeros(len(t))]);velocity=np.column_stack([v,np.zeros(len(t))]);acceleration=np.column_stack([a,np.zeros(len(t))]);tangent=np.tile([1.,0.],(len(t),1));phase=q/1.2
 else:
  u=np.clip(6*r**5-15*r**4+10*r**3,0.,1.);du=30*r*r*(1-r)*(1-r)/T;ddu=60*r*(1-r)*(1-2*r)/(T*T);held=(t<=1.)|(t>=1.+T);du[held]=0.;ddu[held]=0.;k=2*np.pi
  if route_id=='s':local=np.column_stack([1.2*u,.12*np.sin(k*u)]);first=np.column_stack([np.full(len(t),1.2),.12*k*np.cos(k*u)]);second=np.column_stack([np.zeros(len(t)),-.12*k*k*np.sin(k*u)])
  else:local=np.column_stack([.6*(1-np.cos(k*u)),.12*np.sin(2*k*u)]);first=np.column_stack([.6*k*np.sin(k*u),.24*k*np.cos(2*k*u)]);second=np.column_stack([.6*k*k*np.cos(k*u),-.48*k*k*np.sin(2*k*u)])
  endpoints=(u==0.)|(u==1.);local[endpoints,1]=0.
  if route_id=='eight':local[endpoints,0]=0.
  velocity=first*du[:,None];acceleration=second*du[:,None]**2+first*ddu[:,None];tangent=first/np.linalg.norm(first,axis=1)[:,None];phase=u
 angle=np.radians(113. if terrain_id=='mars' else 0.);c,s=np.cos(angle),np.sin(angle);R=np.array([[c,-s],[s,c]]);origin=np.array([-2.4,10.] if terrain_id=='mars' else [0.,0.])
 return dict(reference_xy=local@R.T+origin,reference_velocity_m_s=velocity@R.T,reference_acceleration_m_s2=acceleration@R.T,reference_tangent=tangent@R.T,reference_phase_u=phase,normalized_motion_clock=r,origin=origin,rotation=R,path_local_xy=local)

def rotate(quaternions,vectors):
 q=np.asarray(quaternions,float);q=q/np.linalg.norm(q,axis=1)[:,None];xyz=q[:,1:];v=np.broadcast_to(np.asarray(vectors,float),xyz.shape)
 return v+2*q[:,:1]*np.cross(xyz,v)+2*np.cross(xyz,np.cross(xyz,v))

def angle_degrees(a,b):
 a,b=np.asarray(a,float),np.asarray(b,float)
 return np.degrees(np.arctan2(np.sqrt(np.sum(np.cross(a,b)**2,axis=1)),np.sum(a*b,axis=1)))

def polyline_distance(points,line,chunk=64):
 """Independent perpendicular-line distance with exact endpoint clamping."""
 p,line=np.asarray(points,float),np.asarray(line,float);a,b=line[:-1],line[1:];edge=b-a;length=np.sqrt(np.sum(edge*edge,axis=1));good=length>0;a,b,edge,length=a[good],b[good],edge[good],length[good]
 if not len(edge):raise ValueError('Nonzero finite segment required')
 out=np.empty(len(p))
 for start in range(0,len(p),chunk):
  delta=p[start:start+chunk,None,:]-a[None];along=np.sum(delta*edge[None],axis=2)/(length*length)
  perpendicular=abs(delta[:,:,0]*edge[None,:,1]-delta[:,:,1]*edge[None,:,0])/length
  before=np.sqrt(np.sum(delta*delta,axis=2));after_delta=p[start:start+chunk,None,:]-b[None];after=np.sqrt(np.sum(after_delta*after_delta,axis=2))
  distance=np.where(along<0.,before,np.where(along>1.,after,perpendicular));out[start:start+chunk]=distance.min(axis=1)
 return out

def mask(t,lo,hi,closed=True):return (t>=lo-1e-8)&((t<=hi+1e-8) if closed else (t<hi-1e-8))
def stat(t,x,selection):
 ids=np.flatnonzero(selection&np.isfinite(x))
 if not len(ids):return None
 value=x[ids];at=int(ids[np.argmax(value)])
 return dict(maximum=float(x[at]),rms=float(np.sqrt(np.dot(value,value)/len(value))),peak_time_s=float(t[at]))

KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2','abs_signed_cross_m','abs_signed_along_clock_m']

def signals(p,route_id,terrain_id,definitions):
 t=p['time_s'];q,v=p['exact_qpos'],p['exact_qvel'];ref=known_reference(t,route_id,terrain_id);up=rotate(q[:,3:7],[0.,0.,1.]);target=rotate(p['exact_reference_quat'],[0.,0.,1.]);world=rotate(q[:,3:7],v[:,3:6]);error=q[:,:2]-ref['reference_xy'];tangent=ref['reference_tangent'];cross=error[:,1]*tangent[:,0]-error[:,0]*tangent[:,1];along=np.sum(error*tangent,axis=1);T=definitions['moving_duration_s'][route_id];poly=known_reference(np.linspace(1.,1.+T,definitions['geometry_samples']),route_id,terrain_id)['reference_xy'];goal=known_reference(np.array([1.+T]),route_id,terrain_id)['reference_xy'][0];acc=np.full(len(t),np.nan)
 if len(t)>10:acc[10:]=np.sqrt(np.sum((v[10:,:3]-v[:-10,:3])**2,axis=1))/.05
 own=angle_degrees(up,target);origin,R=ref.pop('origin'),ref.pop('rotation');ref.pop('path_local_xy')
 return dict(ref, time_s=t,xy=q[:,:2],local_xy=(q[:,:2]-origin)@R,path_xy=poly,path_local_xy=(poly-origin)@R,timed_error_m=np.sqrt(np.sum(error*error,axis=1)),geometric_error_m=polyline_distance(q[:,:2],poly),goal_distance_m=np.sqrt(np.sum((q[:,:2]-goal)**2,axis=1)),xy_speed_m_s=np.hypot(v[:,0],v[:,1]),timed_velocity_residual_m_s=np.sqrt(np.sum((v[:,:2]-ref['reference_velocity_m_s'])**2,axis=1)),native_up_error_deg=own,saved_N_up_error_deg=own,absolute_tilt_deg=angle_degrees(up,np.broadcast_to([0.,0.,1.],up.shape)),total_angular_speed_rad_s=np.sqrt(np.sum(world*world,axis=1)),world_z_speed_abs_rad_s=abs(world[:,2]),acceleration_50ms_3d_m_s2=acc,signed_cross_m=cross,signed_along_clock_m=along,abs_signed_cross_m=abs(cross),abs_signed_along_clock_m=abs(along))

def summarize(p,s,summary,route_id,d):
 t=p['time_s'];stop=1.+d['moving_duration_s'][route_id];end=d['end_s'][route_id];windows={};coverage={}
 for name,(lo,hi) in dict(whole=[0.,end],moving=[1.,stop],goal=[stop,end],final=[end-2.,end]).items():
  m=mask(t,lo,hi);coverage[name]=dict(complete=bool(t[0]<=lo+1e-8 and t[-1]>=hi-1e-8),samples=int(m.sum()),observed_end_s=float(min(hi,t[-1])) if t[-1]>=lo-1e-8 else None);windows[name]={}
  for key in KEYS:
   selected=m.copy()
   if key.startswith('acceleration'):selected[:10]=False;selected[10:]&=m[:-10]
   windows[name][key]=stat(t,s[key],selected)
 moving=mask(t,1.,stop,False);whole=mask(t,0.,end);final=mask(t,end-2.,end);full=coverage['whole']['complete'] and len(t)==round(end/.005)+1;tail=coverage['final']['complete'] and int(final.sum())==401
 complete=bool(summary.get('completed') and summary.get('failure') is None and full);checks=[dict(name='complete_no_physical_failure',actual=complete,limit=True,passed=complete)]
 mapping=dict(moving_geometric_rms_m=('geometric_error_m',moving,'rms'),moving_geometric_peak_m=('geometric_error_m',moving,'maximum'),moving_timed_rms_m=('timed_error_m',moving,'rms'),full_timed_peak_m=('timed_error_m',whole,'maximum'),native_up_peak_deg=('native_up_error_deg',whole,'maximum'),native_up_rms_deg=('native_up_error_deg',whole,'rms'),absolute_tilt_peak_deg=('absolute_tilt_deg',whole,'maximum'),planar_speed_peak_m_s=('xy_speed_m_s',whole,'maximum'),acceleration_50ms_3d_peak_m_s2=('acceleration_50ms_3d_m_s2',whole,'maximum'))
 for name,limit in d['practical_screen'].items():
  key,selection,which=mapping[name];value=stat(t,s[key],selection);actual=None if value is None else value[which];checks.append(dict(name=name,actual=actual,limit=limit,passed=bool(full and actual is not None and actual<=limit+1e-12)))
 cfg=d['settling'];good=np.ones(int(final.sum()),bool)
 for name,limit in [('goal_distance_m',cfg['goal_distance_m']),('xy_speed_m_s',cfg['xy_speed_m_s']),('native_up_error_deg',cfg['native_up_error_deg']),('absolute_tilt_deg',cfg['absolute_tilt_deg'])]:good&=s[name][final]<=limit+1e-12
 pos=bool(tail and good.all());rotation=bool(tail and np.all(s['total_angular_speed_rad_s'][final]<=cfg['total_angular_speed_rad_s']+1e-12));checks.extend([dict(name='final2s_position_speed_balance',actual=pos,limit=True,passed=pos),dict(name='final2s_full_platform_rotation',actual=rotation,limit=True,passed=rotation)])
 return dict(rows=len(t),end_s=float(t[-1]),complete_no_physical_failure=complete,windows=windows,window_coverage=coverage,performance_checks=checks,performance_passed=all(c['passed'] for c in checks),decision='PASS_DECLARED_DEMO_CASE' if all(c['passed'] for c in checks) else 'LIMITATIONS_REMAIN',final_window_censored=not tail,historical_world_z_final_passed=bool(tail and np.all(s['world_z_speed_abs_rad_s'][final]<=cfg['historic_world_z_speed_rad_s']+1e-12)))
