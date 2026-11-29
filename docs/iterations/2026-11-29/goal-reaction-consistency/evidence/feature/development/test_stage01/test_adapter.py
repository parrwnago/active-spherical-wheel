from pathlib import Path
import importlib.util
import numpy as np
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

def test_exact_K_prefix_raw_references_and_truthful_allrow_feedback_change():
 ck,cl=Controller(),Controller();K=m.k.FeatureAdapter(ck);L=m.FeatureAdapter(cl);first=None
 for i in range(251):
  old,kd=prior.step(ck,K,i);new,ld=prior.step(cl,L,i)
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
 for i in range(251):prior.step(c,L,i)
 original=c._terrain_feedback
 # Actual native callback is wrapped on the next context by the L adapter;
 # record its held cache before and after through the normal touching branch.
 prior_cache=c._held['vref'].copy();prior.step(c,L,251)
 np.testing.assert_array_equal(c._held['vref'],prior_cache)
 assert L.reaction_pending['cache_restored_to_raw_on_touching']
