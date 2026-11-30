"""Independent read-only review of I115 compact bytes, source archive and links."""
from pathlib import Path
import hashlib,json,re,tarfile,datetime
ROOT=Path(__file__).resolve().parents[4]
HERE=Path(__file__).resolve().parent

def bind(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
 return {'bytes':p.stat().st_size,'sha256':h.hexdigest()}
def load(p):return json.loads(p.read_text())
receipt=load(HERE/'preservation_receipt.json')
manifest=load(HERE/'manifest.json')['files']
for name,expected in manifest.items():assert bind(HERE/name)==expected,name
assert not any(Path(name).suffix=='.npz' for name in manifest)
source=load(HERE/'source_manifest.json')['files']
with tarfile.open(HERE/'exact_new_sources.tar.gz','r:gz') as archive:
 members=archive.getmembers()
 assert len(members)==len(source) and {m.name for m in members}==set(source)
 for member in members:
  data=archive.extractfile(member).read()
  assert {'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()}==source[member.name],member.name
assert bind(HERE/'exact_new_sources.tar.gz')=={k:receipt['new_source_archive'][k] for k in ['bytes','sha256']}
paths=[HERE/'README.md',ROOT/'README.md',ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md',ROOT/'docs/TEAMMATE_HANDOFF.md',ROOT/'docs/iterations/2026-11-30/README.md']
links=[];pending=[]
allowed_pending={ROOT/'results/I115-Mars-contact-companion-presentation-20261130.zip',HERE/'delivery_receipt.json'}
for p in paths:
 for target in re.findall(r'\[[^\]]*\]\(([^)]+)\)',p.read_text()):
  if target.startswith(('https:','http:','mailto:','#')):continue
  if p!=HERE/'README.md' and p!=ROOT/'docs/iterations/2026-11-30/README.md' and '2026-11-30/mars-contact-companion' not in target:continue
  dst=(p.parent/target.split('#')[0]).resolve()
  if dst.exists():links.append({'document':str(p.relative_to(ROOT)),'target':str(dst.relative_to(ROOT))})
  elif dst in allowed_pending:pending.append(str(dst.relative_to(ROOT)))
  else:raise AssertionError('Missing new link '+str(p)+' -> '+target)
report={'iteration':'I-115','passed':True,'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'Independent post-curation byte/archive/new-link review; no physics, rendering, model or metric changes. This script/report are later review artifacts outside the fixed57member source archive.','compact_members_checked':len(manifest),'compact_bytes_checked':sum(x['bytes'] for x in manifest.values()),'source_members_checked':len(source),'source_archive':bind(HERE/'exact_new_sources.tar.gz'),'no_npz_in_compact':True,'available_new_links_checked':len(links),'links':links,'expected_pending_delivery_links':sorted(set(pending)),'source':bind(Path(__file__))}
with (HERE/'preservation_review.json').open('x') as f:json.dump(report,f,indent=2,sort_keys=True);f.write('\n')
print(json.dumps({k:report[k] for k in ['passed','compact_members_checked','source_members_checked','available_new_links_checked','expected_pending_delivery_links']}))
