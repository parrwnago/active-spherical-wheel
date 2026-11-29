"""Curate I101's two saved-data audits; no controller or physics episode."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,tarfile,zipfile,shutil
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent;OTHER=ROOT/'results/reference_state_scope_20261129';DOC=ROOT/'docs/iterations/2026-11-29/reference-scope-audit';RAW=ROOT/'results/I101-reference-scope-audits-full-evidence-20261129.tar.gz';REVIEW=ROOT/'results/I101-reference-scope-audits-review-20261129.zip'
def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def verify_tar(p,files):
 with tarfile.open(p) as a:
  members=[m for m in a.getmembers() if m.isfile()];assert len(members)==len(files)
  for m in members:
   d=a.extractfile(m).read();assert dict(bytes=len(d),sha256=hashlib.sha256(d).hexdigest())==files[m.name]
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--plan-only',action='store_true');a=ap.parse_args();files={}
 for label,root in [('command_scope',HERE),('state_scope',OTHER)]:
  for p in root.rglob('*'):
   if p.is_file() and '__pycache__' not in p.parts:files[f'{label}/{p.relative_to(root)}']=p
 reg=json.loads((HERE/'completed_stage01/registered_before_arrays.json').read_text());sources={}
 for name,expected in reg['sources'].items():
  p=ROOT/name;assert binding(p)==expected;sources['bound_audit_sources/'+name]=p
 p=OTHER/'audit.py';assert binding(p)==json.loads((OTHER/'completed_stage01/registered_before_arrays.json').read_text())['source'];sources['bound_audit_sources/'+str(p.relative_to(ROOT))]=p
 sources['later_curation/curate.py']=Path(__file__)
 if a.plan_only:print(json.dumps(dict(compact_input_files=len(files),compact_input_bytes=sum(p.stat().st_size for p in files.values()),source_members=len(sources),new_physical_episodes=0)));return
 assert not RAW.exists() and not REVIEW.exists();inventory={k:binding(p) for k,p in files.items()};save(DOC/'curation_registration.json',dict(iteration='I-101',utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs=inventory,scope='Two independent source/existing-log audits of one historical I95 R rollout. Zero new physical episodes. No new reduction or controller implementation.'))
 with tarfile.open(RAW,'w:gz') as z:
  for name,p in files.items():z.add(p,arcname=name,recursive=False)
 verify_tar(RAW,inventory);e=DOC/'evidence';e.mkdir(exist_ok=False);selected={}
 for name,p in files.items():
  dst=e/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst);selected[str(dst.relative_to(DOC))]=binding(dst)
 source=DOC/'exact_sources.tar.gz';members={k:binding(p) for k,p in sources.items()}
 with tarfile.open(source,'w:gz') as z:
  for name,p in sources.items():z.add(p,arcname=name,recursive=False)
 verify_tar(source,members);selected[source.name]=binding(source);save(DOC/'source_manifest.json',dict(files=members,scope='Original audit source and bound controller consumer sources, not a new physical controller. Historical input arrays are retained in I95 raw archive and bound by original audit registrations. Curation source separately qualified later.'))
 save(DOC/'manifest.json',dict(iteration='I-101',relative_base='.',files=selected));save(DOC/'curation_receipt.json',dict(iteration='I-101',new_physical_episodes=0,compact_files=len(selected),compact_bytes=sum(x['bytes'] for x in selected.values()),raw_bundle=dict(path=str(RAW.relative_to(ROOT)),**binding(RAW),regular_members=len(files),all_member_sizes_hashes_verified=True),source_archive=dict(path=source.name,**binding(source),regular_members=len(members),all_member_sizes_hashes_verified=True)))
 review={'README.md':DOC/'README.md','command_scope_report.json':HERE/'completed_stage01/report.json','state_scope_report.json':OTHER/'completed_stage01/report.json','command_scope_registration.json':HERE/'completed_stage01/registered_before_arrays.json','state_scope_registration.json':OTHER/'completed_stage01/registered_before_arrays.json','exact_sources.tar.gz':source,'curation_receipt.json':DOC/'curation_receipt.json'};hashes={k:binding(p) for k,p in review.items()}
 with zipfile.ZipFile(REVIEW,'w',zipfile.ZIP_DEFLATED) as z:
  for name,p in review.items():z.write(p,name)
  z.writestr('manifest.json',json.dumps(hashes,indent=2)+'\n')
 with zipfile.ZipFile(REVIEW) as z:
  assert z.testzip() is None
  for name,expected in hashes.items():
   d=z.read(name);assert dict(bytes=len(d),sha256=hashlib.sha256(d).hexdigest())==expected
 for name,p in files.items():assert binding(p)==inventory[name]
 save(DOC/'review_bundle_receipt.json',dict(path=str(REVIEW.relative_to(ROOT)),**binding(REVIEW),members=hashes));print(json.dumps(dict(compact_files=len(selected),compact_bytes=sum(x['bytes'] for x in selected.values()),review_bundle=dict(path=str(REVIEW.relative_to(ROOT)),**binding(REVIEW)))))
if __name__=='__main__':main()
