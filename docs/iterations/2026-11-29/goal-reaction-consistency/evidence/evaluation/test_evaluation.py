"""I105 native integrity remains separate from declared goal-policy validity."""
from pathlib import Path
import importlib.util,json
import numpy as np

spec=importlib.util.spec_from_file_location('i105_primary_contract',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_raw_current_target_view_does_not_mutate_recorded_reference():
 p=dict(time_s=np.arange(3)*.005,exact_reference_quat=np.tile([1.,0,0,0],(3,1)),other=np.ones(3));rows=[dict(raw_native_reference_quat=[0.,0,0,1]) for _ in range(3)]
 raw=m.raw_view(p,rows);assert not np.shares_memory(raw['other'],p['other']);np.testing.assert_array_equal(p['exact_reference_quat'],np.tile([1.,0,0,0],(3,1)))
 np.testing.assert_array_equal(raw['exact_reference_quat'],np.tile([0.,0,0,1],(3,1)))


def test_goal_uses_original_final2s_and_both_target_views():
 d=json.loads(m.DEFS.read_text());assert d['windows']['final']==[131,133] and d['windows']['goal']==[123,133]
 assert d['full_target_views']==['used','raw_current_native']


def test_native_free_heading_failure_is_reported_not_relabelled():
 score=dict(integrity=dict(free_heading=False,other=True),evidence_valid=False,decision='INVALID_EVIDENCE',performance_passed=True)
 outcome=dict(declared_goal_heading_scope_verified=True,K_prefix_parity_passed=True,declared_reaction_consistency_scope_verified=True,source_inputs_unchanged=True)
 result=m.declared_policy_views(score,score,outcome)
 assert result['used_target']['valid'] and not result['used_target']['native_free_heading_actual'] and result['used_target']['original_native_decision']=='INVALID_EVIDENCE'
 assert score['integrity']['free_heading'] is False and score['evidence_valid'] is False
 outcome['K_prefix_parity_passed']=False;assert not m.declared_policy_views(score,score,outcome)['used_target']['valid']
