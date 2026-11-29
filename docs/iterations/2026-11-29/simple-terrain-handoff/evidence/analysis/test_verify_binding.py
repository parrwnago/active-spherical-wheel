from pathlib import Path
import importlib.util,json
import numpy as np
import pytest
p=Path(__file__).with_name('verify_binding.py');s=importlib.util.spec_from_file_location('i109_binding_contract',p);w=importlib.util.module_from_spec(s);s.loader.exec_module(w)
def fixture():
 d=json.loads((w.BASE/'evaluation/definitions.json').read_text());settings=json.loads((w.BASE/'feature/settings.json').read_text());n=2;zero=np.zeros((n,5));raw={k:zero.copy() for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_requested','exact_applied','exact_previous_applied','exact_clipping_command_delta']};raw.update(time_s=np.array([0.,.005]),exact_feedback_gain=np.zeros((n,5,18)),exact_error=np.zeros((n,18)),exact_reference_quat=np.tile([1.,0.,0.,0.],(n,1)),exact_input_bounds=np.tile([1.5,.6,.6,.6,.6],(n,1)),exact_estimated_support_loads_N=np.tile([18.,0.,0.,0.],(n,1)),exact_sync_weights=zero.copy(),command_held_after_row=np.array([True,False]));rows=[]
 for i,t in enumerate(raw['time_s']):
  f=dict(control_index=i,enabled=True,first_enabled_row=i==0,load_fraction_B=0.,preview_weight_B=0.,alpha_before=0.,alpha_target=0.,alpha_after=0.,alpha_step_limit=.005/.12,preview_target_B=0.,projected_axis_norm_B=1.,matching_available=True,matching_eligible=False,matching_B=0.,desired_B=0.,previous_applied_B=0.,native_applied_B=0.,slew_step_limit_m_s=.015,interval_lower_B=-.015,interval_upper_B=.015,used_B=0.,slew_limited=False)
  for k in ['native_requested','native_applied','native_clipping','previous_applied','used_requested','used_applied','used_clipping','handoff_command_delta','actual_input_delta']:f[k]=np.zeros(5)
  rows.append(dict(time_s=t,native_original_boundary_verified=True,candidate_declared_boundary_verified=True,raw_native_reference_quat=raw['exact_reference_quat'][i],feature=f))
 return raw,rows,d,settings

def test_complete_candidate_return_exposes_and_corrects_helper_binding():
 raw,rows,d,settings=fixture();m=w.load(False)
 with pytest.raises(NameError,match='enabled_held_step'):m.audit_policy(raw,rows,'S',d,settings)
 m.enabled_held_step=m.old.enabled_held_step;r=m.audit_policy(raw,rows,'S',d,settings)
 assert r['all_scope_checks_passed'] and r['active_held_rows']==1 and r['enabled_clock_held_B_step_max_m_s']==0.
