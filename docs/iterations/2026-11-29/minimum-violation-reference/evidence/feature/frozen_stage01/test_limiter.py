from pathlib import Path
from types import SimpleNamespace
import importlib.util
import numpy as np
import pytest
from spherical_wheel.reference_effort import ReferenceEffortLimiter
HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i102_composed_adapter_test',HERE/'adapter.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

@pytest.mark.parametrize('direction',[[.2,0,0,0,0],[2.,0,0,0,0],[-2.,0,0,0,0]])
def test_feasible_branch_matches_original_given_same_state(direction):
 old=ReferenceEffortLimiter();new=m.impl.MinimumViolationLimiter();B=np.c_[direction,np.zeros((5,2))];r=np.array([1.,0.,0.]);u=np.asarray(direction)
 for i in range(3):
  a,x=old.update(r,B,u,np.ones(5),i*.005,.005);b,y=new.update(r,B,u,np.ones(5),i*.005,.005)
  np.testing.assert_array_equal(a,b)
  for key in x:
   if isinstance(x[key],np.ndarray):np.testing.assert_array_equal(x[key],y[key])
   else:assert x[key]==y[key]
  assert not y['minimum_violation_fallback']

def test_infeasible_fallback_and_original_recovery_after_changed_history():
 new=m.impl.MinimumViolationLimiter();B=np.zeros((5,3));B[:2,0]=[-2.,2.];r=np.array([1.,0.,0.]);u=np.array([1.,2.,0,0,0.])
 used,d=new.update(r,B,u,np.ones(5),0.,.005)
 assert d['scale']==.75 and not d['feasible_scalar_exists'] and d['minimum_violation_fallback'] and not d['projected_presync_feasible']
 np.testing.assert_array_equal(d['projected_presync_command'],[1.5,1.5,0,0,0])
 old=ReferenceEffortLimiter();old.scale=.75;old.time_s=0.
 small=np.zeros((5,3));small[0,0]=.1
 a,x=old.update(r,small,small@r,np.ones(5),.005,.005);b,y=new.update(r,small,small@r,np.ones(5),.005,.005)
 assert y['scale']==x['scale']==.85;np.testing.assert_array_equal(a,b)

def test_flat_infeasible_fallback_keeps_largest_native_scale():
 new=m.impl.MinimumViolationLimiter();r=np.array([1.,0,0]);B=np.zeros((5,3));u=np.array([2.,0,0,0,0])
 used,d=new.update(r,B,u,np.ones(5),0.,.005)
 assert d['scale']==1. and d['minimum_violation_fallback'];np.testing.assert_array_equal(used,r);assert d['minimum_violation_normalized_peak']==2.

def test_composed_adapter_retains_actual_reference_cache_mutation(monkeypatch):
 class Controller:
  def __init__(self):
   self.plant=SimpleNamespace(data=SimpleNamespace(time=0.,qvel=np.zeros(9)),bounds=np.ones(5),dt=.005)
   self.K=np.zeros((5,18));self.K[:2,15]=[-2.,2.];self.eq=np.array([3.,0,0,0,0]);self.calls=0;self._held=None
  def _terrain_feedback(self,q,v,ff,n,measurement,touching):
   self.calls+=1;e=np.zeros(18);e[15:18]=self.plant.data.qvel[6:9]-v[6:9];self._held=dict(vref=v.copy())
   return self.eq+ff-self.K@e,dict(K=self.K.copy(),error=e,reference_qvel=v.copy())
  def reference_attitude(self,n,a):return np.array([1.,0,0,0])
 c=Controller()
 def native(c,q,v,ff,n,meas,touching):
  e=np.zeros(18);e[15:18]=-v[6:9];return c.eq+ff-c.K@e,c.K.copy(),e
 monkeypatch.setattr(m.original,'native_inputs',native)
 adapter=m.FeatureAdapter(c);q=np.r_[0.,0,0,1.,0,0,0,0,0,0];v=np.r_[np.zeros(6),1.,0,0];ff=np.zeros(5);n=np.array([0.,0,1.])
 with adapter.command_context(np.zeros(2)):u,r=c._terrain_feedback(q,v,ff,n,dict(loads_N={}),True)
 info=dict(requested=u,reference_qpos=q,reference_qvel=v,feedback_reference_qvel=r['reference_qvel'],feedback_gain=r['K'],error=r['error'],rolling_feedforward=ff,reference_quat=q[3:7],estimate=dict(normal=n),equilibrium_command=c.eq,support_command=np.zeros(5),lqr_command=-r['K']@r['error'],sync_weights=np.zeros(5),drive_fade=1.)
 d=adapter.finish(info);adapter.validate(info,np.zeros(2),np.zeros(2),d)
 assert c.calls==1 and d['scale']==.75 and v[6]==.75 and c._held['vref'][6]==.75
 np.testing.assert_array_equal(info['allocation_drive_reference'][:3],[1.,0,0]);np.testing.assert_array_equal(u,[1.5,1.5,0,0,0])
