from pathlib import Path
import importlib.util
import numpy as np
spec=importlib.util.spec_from_file_location('i103_indep_contract',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def test_elapsed_stop_dwell_tau_and_permanent_raw_schedule():
    state=(None,None,None,'moving');first=None
    for i in range(301):
        stop,release,complete,mode,tau,eligible=m.release_schedule(i,20,*state,np.zeros(2) if i>=100 else np.ones(2),np.zeros(2),'idle')
        state=stop,release,complete,mode
        if i<150:assert mode=='moving' and tau==.2
        if i==150:assert mode=='release' and tau==.2
        if i==200:assert abs(tau-.1)<1e-15
        if i>=250:assert mode=='native_goal' and tau==0 and complete==250

def test_planned_acceleration_and_shift_prevent_dwell():
    assert m.release_schedule(100,20,None,None,None,'moving',np.zeros(2),np.ones(2),'idle')[0] is None
    assert m.release_schedule(100,20,None,None,None,'moving',np.zeros(2),np.zeros(2),'shift')[0] is None

def test_prefix_terminal_mask_copy_only():
    p=dict(time_s=np.arange(26601)*.005,command_held_after_row=np.arange(26601)<26600);old=p['command_held_after_row'].copy();px=m.z.prefix(p)
    assert not px['command_held_after_row'][-1] and p['command_held_after_row'][9000];np.testing.assert_array_equal(old,p['command_held_after_row'])
