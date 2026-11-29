"""Later I112 closure/figure/hash QA, no model/threshold/source mutation."""
from pathlib import Path
import hashlib,json,re
from PIL import Image
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];out=BASE/'publication/qa_stage02';out.mkdir(exist_ok=False);reading=BASE/'publication/findings_stage03'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
paths=[BASE/'evaluation/completed_stage01/report.json',BASE/'evaluation/completed_stage01/signals.npz',BASE/'verification/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',BASE/'prediction/completed_stage01/outputs_sealed.json',BASE/'protocol/frozen_stage01/registration.json',BASE/'analysis/reading_scope_stage01/registered_before_reports.json',BASE/'analysis/reading_scope_stage01/closure.json',reading/'artifact_manifest.json',reading/'I112-bank-model-validation.pdf']
save(out/'registered_before_qa.json',dict(source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths},scope='Source/seal/report/figurehash checks, directPNGvisual review, structuralPDFcheck. No newmodel score, thresholds, forecasts orsource changes.'))
p=json.loads(paths[0].read_text());v=json.loads(paths[2].read_text());comparison=json.loads(paths[3].read_text());assert p['overall_status']==v['overall_status']=='FAIL' and comparison['all_agree'];counts={}
for case in ['flat_N','bank_N']:
 for mode,n in [('short',2801),('long',281)]:
  key=case+'__'+mode;q=p['conditions'][key];assert q['rows']==q['expected_rows']==n and q['coverage_complete'] and all(q['integrity'].values()) and all(q['informativeness'].values()) and q['status']=='FAIL';counts[key]=dict(rows=n,coverage_complete=True,integrity_passed=True,status='FAIL')
freeze=json.loads(paths[5].read_text())
for name,value in freeze['source'].items():assert bind(ROOT/name)==value,name
seal=json.loads(paths[4].read_text());sealed=seal['files']
for name,value in sealed.items():assert bind(BASE/'prediction/completed_stage01'/name)==value,name
manifest=json.loads((reading/'artifact_manifest.json').read_text())
for name,value in manifest.items():assert bind(reading/name)==value,name
raw=(reading/'I112-bank-model-validation.pdf').read_bytes();pages=len(re.findall(rb'/Type\s*/Page\b',raw));assert raw.startswith(b'%PDF-') and raw.rstrip().endswith(b'%%EOF') and pages==4
images={}
for path in sorted(reading.glob('*.png')):
 with Image.open(path) as im:im.load();assert im.width>=1500 and im.height>=1000;images[path.name]=list(im.size)
assert len(images)==6
scope=json.loads(paths[6].read_text());assert len(scope['replacements'])==2 and bind(BASE/'publication/findings.py')==scope['frozen_original'];assert json.loads(paths[7].read_text())['frozen_source_unchanged']
save(out/'report.json',dict(passed=True,conditions=counts,primary_independent_scalar_comparisons=comparison['scalar_comparisons'],primary_independent_shared_series=comparison['common_series'],maximum_discrepancy=comparison['maximum_scalar_discrepancy'],frozen_source_files_unchanged=len(freeze['source']),producer_sealed_files_verified=len(sealed),pdf=dict(structural_pages=pages,header_EOF_valid=True,rasterization_checked=False),decoded_source_images=images,manual_review='All4directsourcePNGpages reviewed: axes/legends/units/status/full5–19s coverage readable. SourcePNGpages are not PDF rasterizations.',reading_scope='Finalstage03 adds only2 laterexplanatorysentences separating this private planningmodel from nativeLQR/120ms geometricpreview andI111C/P. Originalstage02 and failedrelative-path invocationstage01 preserved.',no_new_Gazebo=True,no_model_or_controller_change=True))
save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()})
files={str(p.relative_to(BASE)):bind(p) for p in paths+[out/'report.json',out/'artifact_manifest.json']};save(BASE/'publication/final_manifest.json',dict(iteration='I-112',closed=True,overall_status='FAIL',conditions=counts,all_conditions_informative=True,model_adequate=False,planner_or_gain_redesign=False,new_Gazebo_episodes=0,final_reading='publication/findings_stage03/I112-bank-model-validation.pdf',reading_source_qualification='Frozen preregistered plot/data source plus later2-sentence scope wrapper; exact runtimecopy and hashes retained in analysis/reading_scope_stage01. No numerical gate changes.',files=files));print(json.dumps(dict(qa=str(out/'report.json'),final_manifest=str(BASE/'publication/final_manifest.json'))))
