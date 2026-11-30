"""Later exact assembly of three closed qualified I113 independent route groups."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main(a):
 reports=[p.resolve() for p in a.reports];paths=[p for r in reports for p in [r,r.with_name('signals.npz')]];protocol=Path(__file__).resolve().parents[1]/'protocol/frozen_stage01/protocol.json';paths.append(protocol);out=a.output.resolve();out.mkdir(exist_ok=False);inputs={str(p.relative_to(ROOT)):bind(p) for p in paths}
 save(out/'registered_before_reports_arrays.json',dict(iteration='I-113',source=bind(Path(__file__)),inputs=inputs,scope='Later lossless groupreport/signal assembly only. Allunderlyingmetrics/gates remain in closedqualifiedgroupreports. No recomputation, recensoring, case exclusion ornewphysicaltrial.'))
 groups=[json.loads(p.read_text()) for p in reports];definitions=groups[0]['definitions'];wanted=set(definitions['case_ids']);cases={};arrays={};qualifications=[]
 for path,group in zip(reports,groups):
  assert group['iteration']=='I-113' and group['definitions']==definitions and group['case_count']==3 and not group['full_nine_case_suite']
  assert group['metadata_integrity_correction']['only_template_cap_assumption_corrected'] and group['all_selected_integrity_pass']
  assert group['lead_I109_all50_exact']==groups[0]['lead_I109_all50_exact'] and len(group['lead_I109_all50_exact'])==50 and all(group['lead_I109_all50_exact'].values())
  assert not(set(cases)&set(group['cases']));cases.update(group['cases']);qualifications.append(dict(report=str(path.relative_to(ROOT)),binding=bind(path),metadata_correction=group['metadata_integrity_correction']))
  with np.load(path.with_name('signals.npz'),allow_pickle=False) as z:
   assert not(set(arrays)&set(z.files));arrays.update({k:z[k].copy() for k in z.files})
 assert set(cases)==wanted and len(cases)==9
 result=dict(iteration='I-113',definitions=definitions,cases=cases,case_count=9,full_nine_case_suite=True,lead_I109_all50_exact=groups[0]['lead_I109_all50_exact'],all_selected_cases_pass=all(x['performance_passed'] for x in cases.values()),all_selected_integrity_pass=all(x['evidence_valid'] for x in cases.values()),no_controller_change=True,no_old_Mars_parity_claim=True,no_new_physics=True,later_group_assembly=dict(scope='Exactly the nine cases/signalarrays from three closedqualifiedroutegroups; alloriginalphysical/scoring sources remain unchanged. Template/live-cap distinction correction is consumer metadata only.',groups=qualifications))
 save(out/'report.json',result);np.savez_compressed(out/'signals.npz',**arrays)
 with np.load(out/'signals.npz',allow_pickle=False) as z:
  assert set(z.files)==set(arrays)
  assert all(z[k].shape==v.shape and z[k].dtype==v.dtype and z[k].tobytes()==v.tobytes() for k,v in arrays.items())
 for name,value in inputs.items():assert bind(ROOT/name)==value,name
 frozen=json.loads(protocol.read_text());source_checks={name:bind(ROOT/name)['sha256']==digest for name,digest in frozen['source_sha256'].items()};input_checks={name:bind(ROOT/name)['sha256']==digest for name,digest in frozen['input_sha256'].items()};assert all(source_checks.values()) and all(input_checks.values())
 save(out/'frozen_source_input_recheck.json',dict(iteration='I-113',all_sources_unchanged=all(source_checks.values()),all_inputs_unchanged=all(input_checks.values()),source_count=len(source_checks),input_count=len(input_checks),sources=source_checks,inputs=input_checks,no_physics=True,scope='Final read-only frozenfilehash recheck; no metric/policy change.'))
 save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(case_count=9,all_integrity=result['all_selected_integrity_pass'],all_application_pass=result['all_selected_cases_pass'],signal_arrays=len(arrays),all_merged_signal_arrays_byte_exact=True)))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--reports',type=Path,nargs=3,required=True);p.add_argument('--output',type=Path,required=True);main(p.parse_args())
