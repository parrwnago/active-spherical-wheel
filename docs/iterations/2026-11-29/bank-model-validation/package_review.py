"""Later I112 evidence validation/reading bundle; no forecasts or new metrics."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,re,tarfile,zipfile
STUDY=Path(__file__).resolve().parent
ROOT=STUDY.parents[3]
BASE=ROOT/'results/bank_model_validation_20261129'
def bound(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def data_bound(x):return dict(bytes=len(x),sha256=hashlib.sha256(x).hexdigest())
def read(p):return json.loads(p.read_text())
def write(p,d):
 with p.open('x') as f:json.dump(d,f,indent=2,sort_keys=True);f.write('\n')
def main():
 archive=ROOT/'results/I112-bank-model-validation-review-20261129.zip';validation=STUDY/'validation.json';receipt=STUDY/'reading_bundle_receipt.json'
 if any(p.exists() for p in [archive,validation,receipt]):raise FileExistsError('Closed outputs exist; preserve them and choose a new stage.')
 manifest=read(STUDY/'manifest.json')
 for name,expected in manifest['files'].items():assert bound(STUDY/name)==expected,name
 raw=manifest['local_raw_archive'];assert bound(ROOT/raw['path'])=={k:raw[k] for k in ['bytes','sha256']}
 sources=read(STUDY/'source_manifest.json')['files']
 with tarfile.open(STUDY/'exact_sources.tar.gz') as tar:
  members=[m for m in tar.getmembers() if m.isfile()]
  assert len(members)==len(sources) and len({m.name for m in members})==len(members)
  assert {m.name for m in members}==set(sources)
  for m in members:assert data_bound(tar.extractfile(m).read())==sources[m.name],m.name
 curation=read(STUDY/'curation_receipt.json');assert curation['raw_existing_files_unchanged'] and curation['overall_model_status']=='FAIL'
 external=read(STUDY/'curation_registration.json')['external_frozen_inputs']
 for name,expected in external.items():assert bound(ROOT/name)==expected,name
 final=read(BASE/'publication/final_manifest.json')
 for name,expected in final['files'].items():assert bound(BASE/name)==expected,name
 primary=read(BASE/'evaluation/completed_stage01/report.json');comparison=read(BASE/'verification/comparison_stage01/report.json')
 assert comparison['all_agree'] and primary['overall_status']=='FAIL'
 assert all(c['status']=='FAIL' and all(c['integrity'].values()) and all(c['informativeness'].values()) for c in primary['conditions'].values())
 docs=[ROOT/n for n in ['ITERATION_LOG.md','docs/CHATGPT_CONTROL_CONTEXT.md','docs/TEAMMATE_HANDOFF.md','docs/iterations/2026-11-29/README.md','docs/iterations/2026-11-29/REPRODUCE.md']]
 assert 'Revision 43' in docs[1].read_text() and '## 54. I-112:' in docs[1].read_text()
 links=[]
 for name in re.findall(r'\]\(([^)]+)\)',(STUDY/'README.md').read_text()):
  if name.startswith(('https:','http:','#')):continue
  path=STUDY/name.split('#')[0];assert path.exists() or path.resolve()==validation,name;links.append(name)
 write(validation,dict(iteration='I-112',utc=datetime.now(timezone.utc).isoformat(),scope='Later document/evidence check only; no metric recomputation, forecast, tuning or new Gazebo.',passed=True,compact_hashes_checked=len(manifest['files']),source_members_checked=len(sources),full_raw_archive_hash_checked=True,raw_members_verified_by_curator=curation['full_local_archive']['regular_members'],external_input_hashes_checked=len(external),final_manifest_bindings_checked=len(final['files']),all_four_model_accuracy_conditions_fail=True,all_integrity_and_excitation_conditions_pass=True,scalar_comparisons_agree=comparison['scalar_comparisons'],signal_arrays_agree=comparison['common_series'],study_links_checked=links,document_bindings={str(p.relative_to(ROOT)):bound(p) for p in docs}))
 assert all((STUDY/name.split('#')[0]).exists() for name in links)
 files={str(p.relative_to(ROOT)):p for p in STUDY.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
 files.update({str(p.relative_to(ROOT)):p for p in docs})
 guide=ROOT/'docs/iterations/2026-11-26/presentation-preparation/control-and-observer-study-guide.pdf';files[str(guide.relative_to(ROOT))]=guide
 start=('# I-112 reading bundle — 29 November 2026\n\nStart with docs/iterations/2026-11-29/bank-model-validation/README.md and its four-page findings PDF.\nThe latest standalone ChatGPT context is revision43. The older controller/observer study guide supplies the base equations.\n\nAll four model conditions fail accuracy; all coverage/input integrity checks pass. These numbers are private predictor errors, not a newly recorded robot departure.\nThe private predictor is absent from native LQR/120ms geometric preview and I111 C/P. Native remains unchanged.\nNo new Gazebo motion/video is produced. This selected bundle contains compact evidence/source and reading documents; dense forecasts, old inputs and the simulator environment remain separate.\nHistorical links in the context may require the full repository. The external ZIP hash receipt is stored beside the study README in the repository.\n').encode()
 inventory={name:bound(path) for name,path in files.items()};inventory['START_HERE.md']=data_bound(start)
 with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
  for name,path in sorted(files.items()):z.write(path,name)
  z.writestr('START_HERE.md',start);z.writestr('MEMBER_MANIFEST.json',json.dumps(inventory,indent=2,sort_keys=True)+'\n')
 with zipfile.ZipFile(archive) as z:
  assert len(z.namelist())==len(set(z.namelist())) and set(z.namelist())==set(inventory)|{'MEMBER_MANIFEST.json'}
  for name,expected in inventory.items():assert data_bound(z.read(name))==expected,name
 write(receipt,dict(iteration='I-112',archive=str(archive.relative_to(ROOT)),**bound(archive),members=len(inventory)+1,all_member_hashes_verified=True,source=dict(path=str(Path(__file__).relative_to(ROOT)),**bound(Path(__file__))),scope='New selected reading bundle. Older bundles and dense/environment archives unchanged.'))
 print(json.dumps(read(receipt),indent=2))
if __name__=='__main__':main()
