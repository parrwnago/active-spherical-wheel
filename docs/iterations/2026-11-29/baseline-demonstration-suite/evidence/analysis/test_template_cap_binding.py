from pathlib import Path
import importlib.util,copy
s=importlib.util.spec_from_file_location('i113_template_audit_test',Path(__file__).with_name('template_cap_binding.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
def example():
 c=dict(actuation=dict(belt_speed_limit_m_s=.3,torque_limits_Nm=[1.5,.6,.6]),contact=dict(friction=[.7,.005,.0001]));configs={k:copy.deepcopy(c) for k in ['flat','mirror','gazebo_mirror']};d=dict(actuation=dict(design=[1.5,.6,.6,.3,.3],operating=[1.5,.6,.6,.6,.6]));p=dict(config_sha256=m.fingerprint(c),design_bounds=d['actuation']['design'],physical_bounds=d['actuation']['operating'],mirror_bounds=d['actuation']['operating']);return configs,p,d

def test_point3_templates_and_point6_live_bounds_are_both_required():
 c,p,d=example();assert all(m.template_checks(c,p,d).values())

def test_wrong_template_or_wrong_live_bound_is_rejected():
 c,p,d=example();c['mirror']['actuation']['belt_speed_limit_m_s']=.6;assert not all(m.template_checks(c,p,d).values())
 c,p,d=example();p['mirror_bounds']=[1.5,.6,.6,.3,.3];assert not all(m.template_checks(c,p,d).values())

def test_other_generated_configuration_changes_fail_original_fingerprint():
 c,p,d=example();c['gazebo_mirror']['contact']['friction'][0]=.6;assert not m.template_checks(c,p,d)['generated_configs_match_original_fingerprint']
