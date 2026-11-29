"""L: exact K with feedback-private references for goal reaction rotors."""
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
import importlib.util,json,copy
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
def module(path,name):
 s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
k=module(ROOT/'results/goal_heading_brake_20261129/feature/adapter.py','i105_exact_K');r=module(HERE/'references.py','i105_private_reference')
class FeatureAdapter(k.FeatureAdapter):
 def __init__(self,controller):super().__init__(controller);self.reaction_settings=json.loads((HERE/'settings.json').read_text());self.reaction_pending=None
 def reset(self):super().reset();self.reaction_pending=None
 @contextmanager
 def command_context(self,velocity):
  c=self.controller;native=c._terrain_feedback;self.reaction_pending=None;calls=0
  def feedback(qref,vref,feedforward,normal,measurement,touching):
   nonlocal calls
   calls+=1
   if calls!=1:raise AssertionError('One actual native feedback call')
   index=int(round(c.plant.data.time/.005));latch=self.brake.latch_index
   ramp=0. if latch is None else k.b.quintic((index-latch)*.005/self.brake_settings['ramp_s'])
   loads=dict(measurement['loads_N']) if touching else dict(c._held['loads']) if c._held is not None else {name:0. for name in ['shell_A','shell_B','belt_A','belt_B']}
   array=np.array([loads[name] for name in ['shell_A','shell_B','belt_A','belt_B']]);vertical=float(c.plant.data.xmat[c.carrier_id].reshape(3,3)[2,0])
   _,selector=k.b.heading_torque(0.,0.,0.,vertical,array,self.brake_settings)
   raw=np.asarray(vref).copy();measured=np.asarray(c.plant.data.qvel).copy();used=r.private_reference(raw,measured,selector['free_shell_indices'],ramp,selector['eligible'])
   prior_cache=None if c._held is None or 'vref' not in c._held else np.asarray(c._held['vref']).copy()
   command,info=native(qref,used,feedforward,normal,measurement,touching)
   if touching:
    # Native sets this cache before its own private vertical correction. Keep
    # exactly the value it would receive without the goal reference policy.
    c._held['vref']=raw.copy()
   cache_after=None if c._held is None or 'vref' not in c._held else np.asarray(c._held['vref']).copy()
   if touching:np.testing.assert_array_equal(cache_after,raw)
   elif prior_cache is not None:np.testing.assert_array_equal(cache_after,prior_cache)
   np.testing.assert_array_equal(vref,raw)
   raw_error=np.asarray(info['error']).copy()
   for j in (1,2):raw_error[15+j]+=used[6+j]-raw[6+j]
   raw_lqr=-np.asarray(info['K'])@raw_error;used_lqr=-np.asarray(info['K'])@info['error']
   self.reaction_pending=dict(control_index=index,ramp=ramp,selector=selector,raw_native_reference_qvel=raw,private_input_reference_qvel=used.copy(),actual_feedback_reference_qvel=np.asarray(info['reference_qvel']).copy(),measured_qvel=measured,
    raw_counterfactual_error=raw_error,used_error=np.asarray(info['error']).copy(),unchanged_gain=np.asarray(info['K']).copy(),same_state_raw_LQR=raw_lqr,actual_used_LQR=used_lqr,feedback_reference_command_difference=used_lqr-raw_lqr,
    native_cache_before=prior_cache,native_cache_after=cache_after,cache_restored_to_raw_on_touching=bool(touching),touching=bool(touching),original_native_feedback_calls=1,raw_reference_mutated=False,extra_observer_or_preview_calls=0)
   return command,info
  # Install before K/H/G obtain their original native-feedback bound method.
  with patch.object(c,'_terrain_feedback',feedback):
   with super().command_context(velocity):yield
  if self.reaction_pending is None:raise AssertionError('Reaction reference ledger required')
  np.testing.assert_array_equal(self.reaction_pending['selector']['free_shell_indices'],self.heading_pending['goal_brake']['free_shell_indices'])
  assert self.reaction_pending['selector']['eligible']==self.heading_pending['goal_brake']['eligible']
  assert self.reaction_pending['ramp']==self.heading_pending['goal_brake']['ramp']
 def finish(self,info):
  d=super().finish(info);d['reaction_consistency']=copy.deepcopy(self.reaction_pending);info['gap_recovery']=d;info['declared_goal_reaction_reference_allowed']=bool(self.reaction_pending['ramp']>0 and self.reaction_pending['selector']['eligible']);return d
 def validate(self,info,xy,acceleration,d):
  result=super().validate(info,xy,acceleration,d);f=d['reaction_consistency'];c=self.controller;selector=f['selector'];g=d['goal_brake']
  np.testing.assert_array_equal(f['raw_native_reference_qvel'],info['reference_qvel']);np.testing.assert_array_equal(f['measured_qvel'],c.plant.data.qvel)
  expected=r.private_reference(f['raw_native_reference_qvel'],f['measured_qvel'],selector['free_shell_indices'],f['ramp'],selector['eligible'])
  np.testing.assert_array_equal(expected,f['private_input_reference_qvel'])
  expected[2]=-float(np.asarray(d['raw_normal'])[:2]@expected[:2])/max(d['raw_normal'][2],.2)
  np.testing.assert_array_equal(info['feedback_reference_qvel'],expected)
  np.testing.assert_array_equal(f['unchanged_gain'],info['feedback_gain']);np.testing.assert_array_equal(f['used_error'],info['error'])
  np.testing.assert_allclose(f['actual_used_LQR'],info['lqr_command'],atol=1e-12,rtol=0)
  raw_error=np.asarray(info['error']).copy()
  for j in (1,2):raw_error[15+j]+=f['private_input_reference_qvel'][6+j]-f['raw_native_reference_qvel'][6+j]
  np.testing.assert_array_equal(raw_error,f['raw_counterfactual_error']);np.testing.assert_array_equal(-np.asarray(info['feedback_gain'])@raw_error,f['same_state_raw_LQR'])
  if f['native_cache_after'] is not None:np.testing.assert_array_equal(c._held['vref'],f['native_cache_after'])
  assert f['ramp']==g['ramp'] and selector['eligible']==g['eligible'] and selector['free_shell_indices']==g['free_shell_indices']
  assert not f['raw_reference_mutated'] and f['extra_observer_or_preview_calls']==0
  result.update(scope='Exact K plus declared private free-shell rate-reference map across ALL native LQR rows. Raw references/heldcache/nominal/preview unchanged; this is effective feedback-column attenuation, not unchanged closed-loop gains or a stability proof.');return result
