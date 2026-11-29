"""Independent diagnostic arithmetic contracts; no candidate policy imported."""
from pathlib import Path
import importlib.util
import numpy as np
s=importlib.util.spec_from_file_location('i104_independent_contract',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
def test_world_vertical_reaction_sign_and_known_damping():
 out,d=m.reaction(0,0,1,1,[0,18,0,0],1)
 np.testing.assert_array_equal(out,[0,.06,0,0,0]);assert -sum(out)*1==-0.06
 negative,_=m.reaction(0,0,1,-1,[0,18,0,0],1);np.testing.assert_array_equal(negative,-out)
def test_shared_free_shell_torque_and_horizontal_budget():
 out,d=m.reaction(1,0,1,.5,[0,0,9,9],1);assert out[1]==out[2]
 assert abs(sum(out)-.05/np.sqrt(.75))<1e-14 and sum(abs(out))*d['horizontal']<=.05+1e-14
 half,_=m.reaction(1,0,1,.5,[0,0,9,9],.5);np.testing.assert_array_equal(half,.5*out)
def test_zero_load_loaded_shell_and_flat_axis_have_no_authority():
 for load,vert in [([0,0,0,0],1),([9,9,0,0],1),([0,18,0,0],.119)]:
  out,d=m.reaction(1,0,1,vert,load,1);assert not np.any(out) and not d['eligible']
def test_stop_dwell_latches_current_yaw_then_smooth_ramp():
 stop=latch=target=None
 for i in range(151):
  stop,latch,target,ramp,eligible=m.schedule(i,True,'idle',[0,0],[0,0],.001*i,stop,latch,target)
  if i<50:assert latch is None and ramp==0
  if i==50:assert latch==50 and target==.05 and ramp==0
  if i==100:assert ramp==.5
  if i==150:assert ramp==1
 # Losing observedstop after latch does not reset the explicitly declared hold.
 a=m.schedule(151,True,'idle',[.01,0],[0,0],2,stop,latch,target);assert a[1:3]==(50,.05)
def test_failed_dwell_and_heading_wrap():
 stop=latch=target=None
 for i in range(50):stop,latch,target,ramp,_=m.schedule(i,True,'idle',[0,0],[0,0],0,stop,latch,target)
 stop,latch,target,_,_=m.schedule(50,True,'shift',[0,0],[0,0],0,stop,latch,target);assert stop is None and latch is None
 out,d=m.reaction(-np.pi+.01,np.pi-.01,0,1,[0,18,0,0],1);assert abs(d['error']-.02)<1e-14 and abs(out[1]-.004)<1e-14

def test_equivalent_elapsed_time_quintics_allow_double_roundoff():
 differences=[abs(m.quintic(i/100.)-m.quintic(i*.005/.5)) for i in range(101)]
 assert max(differences)<1e-13 and max(differences)>0
