"""Focused I112 status/interior/missing-prediction arithmetic contracts."""
from pathlib import Path
import importlib.util
import numpy as np
s=importlib.util.spec_from_file_location('i112_primary_contract_core',Path(__file__).with_name('core.py'));c=importlib.util.module_from_spec(s);s.loader.exec_module(c)
RULE=dict(velocity=dict(rms_floor=.0002,max_floor=.001,relative_rms=.2,relative_max=.35,required_rms_reduction_vs_nochange=.2),world_angular_velocity=dict(rms_floor=.002,max_floor=.01,relative_rms=.2,relative_max=.35,required_rms_reduction_vs_nochange=.2),up_direction_error_deg=dict(rms_max=.01,maximum_max=.05))

def sample(N=2,L=3):
 r={}
 for key in ['root_velocity','COM_velocity','world_angular_velocity']:
  r[key+'_actual_increment']=np.zeros((N,L,3));r[key+'_predicted_increment']=np.zeros((N,L,3));r[key+'_error']=np.zeros((N,L,3))
 for key in ['up_direction_error_deg','constant_rate_up_direction_error_deg','cross_position_error_m','constant_velocity_cross_position_error_m']:r[key]=np.zeros((N,L))
 for key in ['root_position_error_m','COM_position_error_m']:r[key]=np.zeros((N,L,3))
 return r

def test_low_excitation_improvement_is_notapplicable_but_accuracy_still_enforced():
 actual=np.full((2,3),1e-8);pred=actual+1e-5;d=c.dynamic(actual,pred,RULE['velocity']);assert d['gates']['rms_better_than_nochange'] is None and not d['gates']['informative_actual_increment'];assert d['gates']['increment_rms_error'];assert c.classify(dict(accuracy=True),dict(signal=False),dict(integrity=True))=='INCONCLUSIVE';assert c.classify(dict(accuracy=False),dict(signal=False),dict(integrity=True))=='FAIL'

def test_returning_endpoint_does_not_hide_bad_interior_trajectory():
 r=sample();r['root_velocity_error'][:,1,1]=.4;r['cross_position_error_m'][:,1]=.1;q=c.summarize(r,RULE,dict(complete=True),2);assert q['root_velocity']['error']['maximum']==0.;assert q['interior']['root_velocity_error_worst_per_start']['maximum']==.4;assert q['interior']['cross_position_error_m_worst_per_start']['maximum']==.1

def test_invalid_prediction_is_retained_not_nanmean_rescued():
 r=sample();r['COM_velocity_error'][1,-1]=np.nan;r['COM_velocity_predicted_increment'][1,-1]=np.nan;q=c.summarize(r,RULE,dict(all_prediction_calls_succeeded=False),2);assert q['rows']==2 and q['coverage_complete'];assert q['COM_velocity']['error']['rms'] is None;assert q['COM_velocity']['error']['valid_rows']==1;assert q['status']=='FAIL'
