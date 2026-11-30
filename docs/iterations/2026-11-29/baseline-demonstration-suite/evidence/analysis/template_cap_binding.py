"""Later I113 metadata-only consumer correction; frozen physics/scorer untouched.

Generated design/model JSON retains0.30m/s by original capacity policy. Only
physical and measured-mirror LIVE bounds become0.60. The original verifier
mistakenly demanded0.60 in two generated design-template JSON files.
"""
from pathlib import Path
from unittest.mock import patch
import argparse,copy,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
REG=HERE/'template_cap_binding_registered_stage01/registration.json';ORIGINAL=BASE/'verification/verify.py';CAPACITY=ROOT/'results/current_belt_capacity_20261128/runner/run_case.py'

def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 with Path(p).open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def fingerprint(config):return hashlib.sha256(json.dumps(config,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def template_checks(configs,capacity,definitions):
 checks={}
 for name,config in configs.items():
  checks['config_cap_'+name]=config['actuation']['belt_speed_limit_m_s']==.3 and config['actuation']['torque_limits_Nm']==[1.5,.6,.6]
 checks['generated_configs_match_original_fingerprint']=all(fingerprint(c)==capacity['config_sha256'] for c in configs.values())
 checks['template_design_and_live_operating_limits_distinct']=capacity['design_bounds']==definitions['actuation']['design'] and capacity['physical_bounds']==capacity['mirror_bounds']==definitions['actuation']['operating']
 return checks

def source_files():return [Path(__file__),HERE/'test_template_cap_binding.py',ORIGINAL,BASE/'verification/registered_stage01/registration.json',CAPACITY,BASE/'protocol/frozen_stage01/protocol.json']
def group_files(campaign,route):
 files=[]
 for terrain in ['flat','bank','mars']:
  folder=campaign/(terrain+'_'+route+'_N')
  for name in ['precision.npz','held_inputs.npz','summary.json','outcome.json','runtime_before_physics.json','ground_verification_before_episode.json','capacity_before_controller.json','lifecycle_receipt.json','capture_receipt.json','protocol.json','artifact_manifest.json','workspace/flat/control_schedule.npz','workspace/flat/model_config.json','workspace/mirror/model_config.json','workspace/gazebo/mirror/model_config.json']:files.append(folder/name)
  files.append(campaign/'processes'/(terrain+'_'+route+'_N')/'observed_exit.json')
 files.append(campaign/'flat_straight_N/precision.npz')
 if route=='straight':files.extend([campaign/'flat_straight_N/substeps.npz',campaign/'flat_straight_N/native_I109_all50_receipt.json'])
 return files

def register():
 REG.parent.mkdir(exist_ok=False);sources=source_files();inputs=[BASE/'verification/straight_stage01/report.json',BASE/'evaluation/straight_stage01/report.json',*group_files(BASE/'campaign','straight')]
 for p in sources:
  target=REG.parent/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
 save(REG,dict(iteration='I-113',sources={str(p.relative_to(ROOT)):bind(p) for p in sources},known_straight_inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Later metadata-only assessor correction AFTER straight outcomes/initial INVALID_EVIDENCE report were read. Not blind or new physical experiment. Frozen151executedfiles and original invalidreport preserved. Original capacity source explicitly requires designer/physical/mirror generated configs0.30 while LIVE physical/mirror bounds0.60.',correction='Replace only two wrong generated-template-cap expectations, independently require allthree template fingerprints equal original configSHA, still require runtime capacity and precision livebounds0.60 and design0.30. All12criteria/rawmetrics/commands/trajectories unchanged.',no_frozen_source_edits=True,no_physical_rerun=True,no_performance_gate_change=True))
 print(json.dumps(dict(registration=str(REG),sources=len(sources),known_straight_inputs=len(inputs))))

def verify_registration(r):
 for name,value in {**r['sources'],**r['known_straight_inputs']}.items():assert bind(ROOT/name)==value,name

def run(a):
 r=json.loads(REG.read_text());verify_registration(r);campaign=a.campaign.resolve();inputs={str(p.relative_to(ROOT)):bind(p) for p in group_files(campaign,a.route)}
 runpath=HERE/'template_cap_binding_runs'/a.output.name;runpath.mkdir(parents=True,exist_ok=False)
 save(runpath/'registered_before_corrected_payloads.json',dict(iteration='I-113',source_registration=bind(REG),sources=r['sources'],inputs=inputs,output=str(a.output.resolve().relative_to(ROOT)),scope=r['scope'],same_fixed_wrapper_for_remaining_groups=True))
 spec=importlib.util.spec_from_file_location('i113_unchanged_original_verifier',ORIGINAL);original=importlib.util.module_from_spec(spec);spec.loader.exec_module(original);original_metadata=original.case_metadata;original_save=original.save;ledgers={}
 def corrected(folder,case,definitions):
  result=original_metadata(folder,case,definitions);checks,outcome,runtime,capacity,ground,capture=result;configs={name.replace('/','_'):json.loads((folder/'workspace'/name/'model_config.json').read_text()) for name in ['flat','mirror','gazebo/mirror']};newchecks=template_checks(configs,capacity,definitions);before={name:checks[name] for name in ['config_cap_flat','config_cap_mirror','config_cap_gazebo_mirror']};checks.update(newchecks);ledgers[case]=dict(original_template_flags=before,corrected_template_flags=newchecks,template_fingerprints={k:fingerprint(v) for k,v in configs.items()},expected_original_config_sha256=capacity['config_sha256'],actual_live_physical_bounds=capacity['physical_bounds'],actual_live_mirror_bounds=capacity['mirror_bounds'])
  return result
 def qualified_save(path,value):
  if Path(path).name=='report.json' and Path(path).parent==a.output.resolve():
   value=dict(value,metadata_integrity_correction=dict(source_registration=str(REG.relative_to(ROOT)),registration_sha256=bind(REG)['sha256'],run_binding=str((runpath/'registered_before_corrected_payloads.json').relative_to(ROOT)),scope=r['scope'],only_template_cap_assumption_corrected=True,no_metrics_or_performance_gate_change=True,no_physical_rerun=True))
  return original_save(path,value)
 args=argparse.Namespace(campaign=campaign,route=a.route,seal=a.seal,output=a.output.resolve())
 with patch.object(original,'case_metadata',corrected),patch.object(original,'save',qualified_save):original.run(args)
 verify_registration(r)
 for name,value in inputs.items():assert bind(ROOT/name)==value,name
 report=json.loads((a.output/'report.json').read_text());save(runpath/'report.json',dict(iteration='I-113',scope=r['scope'],corrected_output=dict(path=str((a.output/'report.json').resolve().relative_to(ROOT)),**bind(a.output/'report.json')),cases=ledgers,all_corrected_integrity_pass=report['all_selected_integrity_pass'],performance_checks_unchanged=True,frozen_sources_inputs_unchanged=True,no_physics=True))
 print(json.dumps(dict(corrected_report=str(a.output/'report.json'),all_integrity_pass=report['all_selected_integrity_pass'])))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--route',choices=['straight','s','eight']);p.add_argument('--seal',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
