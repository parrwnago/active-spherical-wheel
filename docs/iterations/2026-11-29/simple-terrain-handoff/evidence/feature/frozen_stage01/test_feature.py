"""I109 scope contracts: same I108 algorithm, row-zero activation only."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import json
import numpy as np

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i109_feature_test',HERE/'adapter.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_only_control_setting_change_is_enable_zero():
    old=json.loads((m.OLD_DIR/'settings.json').read_text());new=json.loads((HERE/'settings.json').read_text())
    differences={key for key in old if old[key]!=new[key]}
    assert differences=={'iteration','variant','scope','enable_control_index'}
    assert old['enable_control_index']==4000 and new['enable_control_index']==0
    assert issubclass(m.FeatureAdapter,m.old.FeatureAdapter)


def test_row_zero_alpha_and_actual_input_slew_use_same_inherited_law():
    controller=SimpleNamespace()
    adapter=m.FeatureAdapter(controller)
    p=adapter.policy;target=dict(target_surface_speed_m_s=.4,predicted_control_axis_norm=1.)
    first=p.update(0.,.56,0.,.6,1.,0.,target)
    assert first['enabled'] and first['first_enabled_row'] and first['alpha_after']==0.
    assert first['used_B']==.015
    second=p.update(.005,.56,-.2,.6,1.,0.,target)
    assert second['alpha_after']==.005/.12
    assert second['used_B']==-.185


def test_long_state_sequence_is_exactly_base_algorithm_with_new_settings():
    a=m.FeatureAdapter(SimpleNamespace());b=m.old.policy.BeltHandoff(a.settings)
    previous=0.
    for index in range(200):
        load=1. if index%7<3 else 0.
        weight=0. if load else 1.
        native=.55 if index%13<6 else -.4
        target=dict(target_surface_speed_m_s=.02*np.sin(index),predicted_control_axis_norm=1.)
        d=a.policy.update(index*.005,native,previous,.6,load,weight,target)
        expected=b.update(index*.005,native,previous,.6,load,weight,target)
        assert d==expected
        previous=d['used_B']
