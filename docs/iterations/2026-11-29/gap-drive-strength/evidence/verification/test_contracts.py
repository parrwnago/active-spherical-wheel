"""New-term closure must be explicit; unchanged final row remains unheld."""
from pathlib import Path
import importlib.util
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('i97_independent_test',Path(__file__).with_name('verify.py'))
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)


def sample():
    p=dict(time_s=np.array([0.,.005]),command_held_after_row=np.array([True,False]))
    for key in ['exact_applied','exact_requested','exact_previous_applied','exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta']:p[key]=np.zeros((2,5))
    p['exact_input_bounds']=np.tile([1.5,.6,.6,.6,.6],(2,1));return p


def test_extra_is_required_in_command_closure():
    p=sample();extra=np.zeros((2,5));extra[:,0]=.1;p['exact_requested']=extra.copy();p['exact_applied']=extra.copy();p['exact_previous_applied'][1]=extra[0]
    assert v.command_metrics(p,extra)['clip_identity']
    with pytest.raises(AssertionError):v.command_metrics(p,np.zeros_like(extra))


def test_clipped_exposure_excludes_terminal_unheld_row():
    p=sample();p['exact_requested'][1,0]=2.;p['exact_applied'][1,0]=1.5;p['exact_clipping_command_delta'][1,0]=-.5;p['exact_lqr_command'][1,0]=2.
    result=v.command_metrics(p,np.zeros((2,5)))
    assert result['own']['clipped_any_seconds']==0 and result['held_seconds']==.005
