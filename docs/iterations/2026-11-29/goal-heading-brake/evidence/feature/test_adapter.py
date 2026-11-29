from pathlib import Path
from unittest.mock import patch
import importlib.util
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(p,name):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
m=module(HERE/'adapter.py','i104_adapter_test');old=module(ROOT/'results/gap_coordinated_recovery_20261129/feature/test_adapter.py','i104_H_fixture')
class Controller(old.Controller):
 def __init__(self):
  super().__init__();self.heading_reference=7.;self.plant.model=object();self.heading_calls=0
 def _heading_torque(self,yaw):self.heading_calls+=1;return np.zeros(5),float((yaw-self.heading_reference+np.pi)%(2*np.pi)-np.pi)
def velocity(model,data,typ,index,out,local):out[:]=0.;out[2]=-.5

def step(c,a,i):
 angle=.02+.01*np.sin(i*.05);normal=np.array([np.sin(angle),0.,np.cos(angle)]);c.estimator.normal=normal.copy();c.plant.data.time=max(0.,i*.005-2e-11)
 if i>=100:c.plant.data.xmat[1]=np.array([[np.sqrt(.19),0,-.9],[0,1,0],[.9,0,np.sqrt(.19)]]).reshape(9)
 desired=np.array([.02,0.]) if i<100 else np.zeros(2);acc=np.array([.001,0.]) if i<100 else np.zeros(2);v=np.r_[desired,np.zeros(7)];ff=np.zeros(5);loads=dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.)
 with patch.object(m.mujoco,'mj_objectVelocity',velocity),a.command_context(desired):
  q=np.r_[0.,0.,1.,1.,0.,0.,0.,0.,0.,0.];q[3:7]=c.reference_attitude(normal,acc);raw=q[3:7].copy();command,r=c._terrain_feedback(q,v,ff,normal,dict(loads_N=loads),True)
  # Switch inferred support to a belt after native feedback only in this
  # synthetic fixture, so its free-shell branch can be exercised independently.
  c._held['loads']=dict(shell_A=0.,shell_B=0.,belt_A=9.,belt_B=9.)
  heading,error=c._heading_torque(.3+.001*i);used=command+heading;actualdelta=used-command
  info=dict(requested=used,reference_qpos=q,reference_qvel=v,reference_quat=raw,feedback_reference_qvel=r['reference_qvel'],feedback_gain=r['K'],error=r['error'],rolling_feedforward=ff,equilibrium_command=np.zeros(5),support_command=r['support_torque'],lqr_command=-r['K']@r['error'],transition_command_delta=np.zeros(5),heading_command=actualdelta,heading_error_rad=error,fade_command_delta=np.zeros(5),sync_weights=np.zeros(5),drive_fade=1.,estimate=dict(normal=normal))
 d=a.finish(info)
 if hasattr(a,'brake'):a.validate(info,np.zeros(2),acc,d)
 return info,d

def test_exact_H_until_brake_and_unchanged_reference_feedback_consumers():
 ch,ck=Controller(),Controller();H=m.h.FeatureAdapter(ch);K=m.FeatureAdapter(ck);first=None
 for i in range(251):
  old,hd=step(ch,H,i);new,kd=step(ck,K,i)
  if not np.array_equal(old['requested'],new['requested']) and first is None:first=i
  if i<=150:
   assert old['heading_error_rad']==new['heading_error_rad']
   for key in ['requested','reference_qpos','reference_qvel','feedback_gain','error','support_command']:np.testing.assert_array_equal(old[key],new[key])
  for key in ['reference_qpos','reference_qvel','feedback_reference_qvel','feedback_gain','error','rolling_feedforward','support_command','lqr_command']:np.testing.assert_array_equal(old[key],new[key])
  np.testing.assert_array_equal(hd['control_normal'],kd['control_normal']);assert ck.heading_reference==7.
 assert first==151 and kd['goal_brake']['latched_heading_rad']==.3+.001*150 and ck.heading_calls==251
 assert np.any(kd['goal_heading_command']) and new['declared_goal_heading_allowed']
 K.reset();assert K.brake.target is None and K.filter.snapshot() is None

def test_repeated_raw_accessor_does_not_advance_goal_state():
 c=Controller();K=m.FeatureAdapter(c);step(c,K,0);before=K.brake.last.copy();c.reference_attitude(c.estimator.normal,np.zeros(2));assert K.brake.index==before['control_index']
