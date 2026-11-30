"""Post-outcome exact straight metric invariance proof for metadata correction."""
from pathlib import Path
import hashlib,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3];BASE=Path(__file__).resolve().parents[1];OUT=BASE/'analysis/template_cap_metrics_same_stage01'
def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main():
 OUT.mkdir(exist_ok=False);paths=[BASE/'verification'/stage/name for stage in ['straight_stage01','straight_stage02'] for name in ['report.json','signals.npz']];protocol=BASE/'protocol/frozen_stage01/protocol.json'
 save(OUT/'registered_before_comparison.json',dict(iteration='I-113',source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths+[protocol]},scope='Explicit post-straight-outcome exact originalINVALID_EVIDENCE versus qualifiedmetadatareport invariance audit. Not another independentmetricmethod, newperformancegate, physicaltrial or modelchange.'))
 old,new=[json.loads(paths[i].read_text()) for i in [0,2]];assert set(old['cases'])==set(new['cases']);keys=['rows','end_s','complete_no_physical_failure','windows','window_coverage','performance_checks','performance_passed','final_window_censored','historical_world_z_final_passed'];checks={case:{key:row[key]==new['cases'][case][key] for key in keys} for case,row in old['cases'].items()}
 integrity={}
 for case,row in old['cases'].items():
  a,b=row['integrity'],new['cases'][case]['integrity'];changed={key:dict(before=a.get(key),after=b.get(key)) for key in set(a)|set(b) if a.get(key)!=b.get(key)};allowed={'config_cap_mirror','config_cap_gazebo_mirror','generated_configs_match_original_fingerprint','template_design_and_live_operating_limits_distinct'};assert set(changed)<=allowed
  integrity[case]=dict(changed_checks=changed,old_evidence_valid=row['evidence_valid'],new_evidence_valid=new['cases'][case]['evidence_valid'],only_declared_metadata_checks_changed=True)
 arrays={}
 with np.load(paths[1],allow_pickle=False) as a,np.load(paths[3],allow_pickle=False) as b:
  assert set(a.files)==set(b.files)
  for key in a.files:arrays[key]=a[key].shape==b[key].shape and a[key].dtype==b[key].dtype and a[key].tobytes()==b[key].tobytes()
 frozen=json.loads(protocol.read_text());frozen_sources={name:bind(ROOT/name)['sha256']==digest for name,digest in frozen['source_sha256'].items()};frozen_inputs={name:bind(ROOT/name)['sha256']==digest for name,digest in frozen['input_sha256'].items()}
 passed=all(all(c.values()) for c in checks.values()) and all(arrays.values()) and all(frozen_sources.values()) and all(frozen_inputs.values());save(OUT/'report.json',dict(iteration='I-113',passed=passed,case_count=3,exact_performance_window_field_checks=checks,metadata_integrity_changes=integrity,exact_signal_arrays=arrays,all_signal_arrays_byte_exact=all(arrays.values()),frozen151sources_unchanged=all(frozen_sources.values()),frozen84inputs_unchanged=all(frozen_inputs.values()),source_count=len(frozen_sources),input_count=len(frozen_inputs),no_new_physics=True,no_threshold_or_metric_change=True));print(json.dumps(dict(passed=passed,cases=3,byte_exact_signal_arrays=len(arrays),frozen_sources=len(frozen_sources),frozen_inputs=len(frozen_inputs))));assert passed
if __name__=='__main__':main()
