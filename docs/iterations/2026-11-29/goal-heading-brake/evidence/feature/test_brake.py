from pathlib import Path
import importlib.util,json
import numpy as np
import pytest
HERE=Path(__file__).resolve().parent;s=importlib.util.spec_from_file_location('i104_pure_test',HERE/'brake.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m);C=json.loads((HERE/'settings.json').read_text())
def update(f,i,velocity=None,acc=None,Gmode='idle',active=True,yaw=.3):return f.update(max(0,i*.005-2e-11),active,np.zeros(2) if velocity is None else velocity,np.zeros(2) if acc is None else acc,Gmode,yaw,-.5,.9,[0,0,9,9])
def test_elapsed_dwell_latch_current_heading_ramp_and_reset():
 f=m.GoalHeadingBrake(C)
 for i in range(201):
  d=update(f,i,yaw=.3+.001*i)
  if i<50:assert not d['latched'] and not np.any(d['goal_heading_command'])
  if i==50:assert d['latched'] and d['latched_heading_rad']==.35 and d['ramp']==0
  if i==100:assert d['ramp']==.5
  if i>=150:assert d['ramp']==1
 assert d['latched_heading_rad']==.35
 f.reset();assert not update(f,0)['latched']
def test_nonzero_acceleration_and_shift_reset_dwell():
 f=m.GoalHeadingBrake(C)
 for i in range(100):d=update(f,i,acc=[.001,0])
 assert not d['latched']
 for i in range(100,200):d=update(f,i,Gmode='shift')
 assert not d['latched']
 for i in range(200,230):update(f,i)
 update(f,230,velocity=[.01,0])
 for i in range(231,281):d=update(f,i)
 assert not d['latched'];assert update(f,281)['latched']
def test_no_H_activation_never_latches():
 f=m.GoalHeadingBrake(C)
 for i in range(100):d=update(f,i,active=False)
 assert not d['latched']
def test_native_reaction_arithmetic_and_torque_horizontal_budgets():
 for vertical in [.12,.3,.9,1.,-.3,-1.]:
  for loads in [[0,0,9,9],[0,18,0,0],[18,0,0,0]]:
   torque,d=m.heading_torque(1.,0.,-.7,vertical,loads,C);err=.5;wanted=-(.2*err+.06*(-.7));limit=min(.15,.05/max(np.sqrt(1-vertical**2),1e-6));free=[j+1 for j in range(2) if loads[j]<=.05*sum(loads)];expected=np.zeros(5);expected[free]=np.clip(-wanted/vertical,-limit,limit)/len(free)
   np.testing.assert_array_equal(torque,expected);assert np.sum(abs(torque))<=.15+1e-14;assert np.sum(abs(torque))*np.sqrt(1-vertical**2)<=.05+1e-14
   assert torque[0]==torque[3]==torque[4]==0
@pytest.mark.parametrize('loads,vertical', [([9,9,0,0],.8),([0,18,0,0],.119),([0,0,0,0],.9)])
def test_free_or_lever_ineligible_zero(loads,vertical):
 torque,d=m.heading_torque(1,0,1,vertical,loads,C);assert not d['eligible'] and not np.any(torque)
def test_wrap_clamp_repeatedtime_noalias_and_skippedtime():
 f=m.GoalHeadingBrake(C);d=update(f,0);d['planned_velocity'][0]=999
 np.testing.assert_array_equal(update(f,0)['planned_velocity'],np.zeros(2))
 with pytest.raises(ValueError,match='missing'):update(f,2)
 torque,d=m.heading_torque(-np.pi+.01,np.pi-.01,0,1,[0,18,0,0],C);assert abs(d['error_rad']-.02)<1e-14
