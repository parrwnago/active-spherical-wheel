"""I102 unchanged prospective R criteria and complete late-response coverage."""
from pathlib import Path
import importlib.util,json
import numpy as np

spec=importlib.util.spec_from_file_location('i102_eval_contract',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_original_R_all_numeric_criteria_remain_unchanged():
    d=json.loads(m.DEFS.read_text());prior=json.loads((m.ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json').read_text())
    for k,v in prior['reference'].items():
        if k!='candidate':assert d['reference'][k]==v
    assert d['shared_safety']==prior['shared_safety']


def test_late_jerk_is_inside_whole_and_late_windows_and_tail_is_complete():
    t=np.arange(9001)*.005;late=m.mask(t,31.4,32.4);whole=m.mask(t,0,45)
    assert late[6424] and whole[6424] and t[6424]==32.12
    d=json.loads(m.DEFS.read_text());assert d['diagnostic_windows']['late_burst']==[31.4,32.4]
    tail=m.mask(t,*d['reference']['tail_window_s']);assert np.count_nonzero(tail)==401
