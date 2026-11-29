from pathlib import Path
import importlib.util
import numpy as np
from unittest.mock import patch
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(p,name):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
m=module(HERE/'adapter.py','i105_adapter_test');prior=module(ROOT/'results/goal_heading_brake_20261129/feature/test_adapter.py','i105_exact_K_test_fixture')
class Controller(prior.Controller):
 def __init__(self):
  super().__init__();self.K[:,16]=np.array([.002,.02,.003,.004,.005]);self.K[:,17]=np.array([.001,.003,.02,.005,.004]);self.plant.data.qvel[7:9]=[-5.,-4.]
 def _terrain_feedback(self,q,v,ff,normal,measurement,touching):
  command,info=super()._terrain_feedback(q,v,ff,normal,measurement,touching)
  if touching:self._held.update(vref=np.asarray(v).copy(),gain=info['K'].copy(),feedforward=np.asarray(ff).copy())
  info['error'][15:18]=self.plant.data.qvel[6:9]-v[6:9]
  return ff+info['support_torque']-self.K@info['error'],info

def step(c,a,i,touching=True,raw_shell_ref=0.):
 angle=.02+.01*np.sin(i*.05);normal=np.array([np.sin(angle),0.,np.cos(angle)]);c.estimator.normal=normal.copy();c.plant.data.time=max(0.,i*.005-2e-11)
 if i>=100:c.plant.data.xmat[1]=np.array([[np.sqrt(.19),0,-.9],[0,1,0],[.9,0,np.sqrt(.19)]]).reshape(9)
 desired=np.array([.02,0.]) if i<100 else np.zeros(2);acc=np.array([.001,0.]) if i<100 else np.zeros(2);v=np.r_[desired,np.zeros(7)];v[7]=raw_shell_ref;ff=np.zeros(5)
 loads=dict(shell_A=9.,shell_B=9.,belt_A=0.,belt_B=0.) if i<100 else dict(shell_A=0.,shell_B=0.,belt_A=9.,belt_B=9.)
 if not touching:loads={name:0. for name in loads}
 with patch.object(prior.m.mujoco,'mj_objectVelocity',prior.velocity),a.command_context(desired):
  q=np.r_[0.,0.,1.,1.,0.,0.,0.,0.,0.,0.];q[3:7]=c.reference_attitude(normal,acc);raw=q[3:7].copy();command,r=c._terrain_feedback(q,v,ff,normal,dict(loads_N=loads),touching)
  heading,error=c._heading_torque(.3+.001*i);used=command+heading;actualdelta=used-command
  info=dict(requested=used,reference_qpos=q,reference_qvel=v,reference_quat=raw,feedback_reference_qvel=r['reference_qvel'],feedback_gain=r['K'],error=r['error'],rolling_feedforward=ff,equilibrium_command=np.zeros(5),support_command=r['support_torque'],lqr_command=-r['K']@r['error'],transition_command_delta=np.zeros(5),heading_command=actualdelta,heading_error_rad=error,fade_command_delta=np.zeros(5),sync_weights=np.zeros(5),drive_fade=1.,estimate=dict(normal=normal))
 d=a.finish(info);a.validate(info,np.zeros(2),acc,d);return info,d

def test_exact_K_prefix_raw_references_and_truthful_allrow_feedback_change():
 ck,cl=Controller(),Controller();K=m.k.FeatureAdapter(ck);L=m.FeatureAdapter(cl);first=None
 for i in range(251):
  old,kd=step(ck,K,i);new,ld=step(cl,L,i)
  if not np.array_equal(old['requested'],new['requested']) and first is None:first=i
  if i<=150:
   for key in ['requested','reference_qpos','reference_qvel','feedback_reference_qvel','feedback_gain','error','support_command','heading_error_rad']:np.testing.assert_array_equal(old[key],new[key])
  for key in ['reference_qpos','reference_qvel','feedback_gain','rolling_feedforward','support_command']:np.testing.assert_array_equal(old[key],new[key])
  np.testing.assert_array_equal(ck._held['vref'],cl._held['vref']);np.testing.assert_array_equal(ld['native_vref'],new['reference_qvel'])
  np.testing.assert_array_equal(kd['goal_heading_command'],ld['goal_heading_command'])
 assert first==151
 np.testing.assert_array_equal(new['feedback_reference_qvel'][7:9],cl.plant.data.qvel[7:9]);np.testing.assert_array_equal(new['error'][16:18],np.zeros(2))
 assert np.count_nonzero(ld['reaction_consistency']['feedback_reference_command_difference'])==5
 assert not np.any(cl._held['vref'][7:9])
 L.reset();assert L.brake.target is None and L.reaction_pending is None

def test_non_touching_cache_preserved_and_selector_matches_current_held_loads():
 # Exercise the private proxy directly through an already-latched fixture.
 c=Controller();L=m.FeatureAdapter(c)
 for i in range(251):step(c,L,i)
 original=c._terrain_feedback
 # Actual native callback is wrapped on the next context by the L adapter;
 # record its held cache before and after through the normal touching branch.
 prior_cache=c._held['vref'].copy();step(c,L,251,touching=False,raw_shell_ref=.123)
 np.testing.assert_array_equal(c._held['vref'],prior_cache)
 assert not L.reaction_pending['cache_restored_to_raw_on_touching']
 assert L.reaction_pending['raw_native_reference_qvel'][7]==.123
