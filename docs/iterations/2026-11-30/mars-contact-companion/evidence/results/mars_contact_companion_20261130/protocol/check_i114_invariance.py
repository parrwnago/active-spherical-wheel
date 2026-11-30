"""Post-render read-only verification of preserved I114 files; no physics."""
from pathlib import Path
import hashlib,json,datetime
ROOT=Path(__file__).resolve().parents[3]
BASE=ROOT/'results/mars_long_demonstration_20261129'
OLD_DOCS=ROOT/'docs/iterations/2026-11-29/mars-long-demonstration'
OUT=Path(__file__).with_name('old_I114_invariance_stage01.json')
def digest(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return {'bytes':path.stat().st_size,'sha256':h.hexdigest()}
def files(folder):
 return [p for p in folder.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc']
reg=OLD_DOCS/'curation_registration.json'
r=json.loads(reg.read_text());counts={}
assert {str(p.relative_to(ROOT)) for p in files(BASE)}==set(r['original_study_files'])
for group in ['original_study_files','external_registered_inputs','preservation_sources_and_setup','later_post_record_assessment_files']:
 for name,expected in r[group].items():assert digest(ROOT/name)==expected,name
 counts[group]=len(r[group])
archives=[ROOT/'results/I114-Mars-long-demonstration-full-evidence-20261129.tar.gz',ROOT/'results/I114-Mars-long-demonstration-presentation-20261129.zip',OLD_DOCS/'exact_sources.tar.gz']
cur=json.loads((OLD_DOCS/'curation_receipt.json').read_text());delivery=json.loads((OLD_DOCS/'delivery_receipt.json').read_text())
expected=[cur['full_local_archive'],delivery['zip'],cur['exact_source_archive']]
for path,value in zip(archives,expected):assert digest(path)=={k:value[k] for k in ['bytes','sha256']},str(path)
report={'iteration':'I-115','passed':True,'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'Post-render preservation check of all previously curated I114 files/inputs/olderhelpers and archives. Root/global teaching notes may evolve; sealed I114 data and copies remain untouched. No physics or scientific reanalysis.','old_curation_registration':digest(reg),'checked_groups':counts,'same_old_BASE_file_set':True,'all_bound_old_bytes_unchanged':True,'archives':{str(p.relative_to(ROOT)):digest(p) for p in archives},'source':digest(Path(__file__))}
with OUT.open('x') as f:json.dump(report,f,indent=2,sort_keys=True);f.write('\n')
print(json.dumps({'passed':True,'counts':counts,'receipt':str(OUT.relative_to(ROOT))}))
