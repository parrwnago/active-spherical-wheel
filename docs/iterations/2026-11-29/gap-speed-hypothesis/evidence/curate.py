"""I106 compact saved-data evidence; no physics or repeat reductions."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil,tarfile
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent;DOC=ROOT/'docs/iterations/2026-11-29/gap-speed-hypothesis'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def main():
 DOC.mkdir(parents=True,exist_ok=True);out=DOC/'evidence';out.mkdir(exist_ok=False);files=[]
 for p in HERE.rglob('*'):
  if p.is_file() and '__pycache__' not in p.parts and 'source' not in p.relative_to(HERE).parts:files.append(p)
 inventory={str(p.relative_to(HERE)):bind(p) for p in files};save(DOC/'curation_registration.json',dict(iteration='I-106',utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs=inventory,new_physics=False,scope='Compact readonly audit of existingsealedruns. No denseinputNPZ/JSONL copied; originalarchives/inputhashes remainrequired.'))
 members={}
 for p in files:
  rel=p.relative_to(HERE);dest=out/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest);assert bind(dest)==inventory[str(rel)];members[str(dest.relative_to(DOC))]=bind(dest)
 reg=json.loads((HERE/'registered_stage01/registration.json').read_text());sources={}
 for name,expected in reg['sources'].items():
  p=HERE/'registered_stage01/source'/name;assert bind(p)==expected; sources['registered_audit_source/'+name]=p
 for p in [HERE/'development/setup_stage01/audit.py',Path(__file__)]:sources['later_or_development/'+str(p.relative_to(HERE))]=p
 archive=DOC/'exact_sources.tar.gz';bindings={name:bind(p) for name,p in sources.items()}
 with tarfile.open(archive,'w:gz') as tar:
  for name,p in sources.items():tar.add(p,arcname=name,recursive=False)
 with tarfile.open(archive) as tar:
  regular=[m for m in tar.getmembers() if m.isfile()];assert len(regular)==len(bindings)
  for m in regular:
   data=tar.extractfile(m).read();assert dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())==bindings[m.name]
 members[archive.name]=bind(archive);save(DOC/'source_manifest.json',dict(files=bindings,scope='registered_audit_source/ is exact source for this saved-data reduction, NOT a new physicaltrial; later_or_development/ preserves pre-registration syntaxsetup failure and curationcode. Recordedphysics sources remain in original I91/I94/I95/I97/I99 archives.'))
 save(DOC/'manifest.json',dict(iteration='I-106',files=members));save(DOC/'curation_receipt.json',dict(iteration='I-106',new_physical_episodes=0,compact_files=len(members),compact_bytes=sum(x['bytes'] for x in members.values()),source_archive=dict(path=archive.name,**bind(archive),regular_members=len(bindings),all_hashes_verified=True),scope='No physics/controller/default/oldartifactchanges. Rawexistinginputs remain atboundhistoricalpaths, notduplicated. Figurevisuallyreviewed; readablefacts/backendevidence retained.'))
 for name,binding in members.items():assert bind(DOC/name)==binding
 print(json.dumps(dict(compact_files=len(members),compact_bytes=sum(x['bytes'] for x in members.values()),source_members=len(bindings))))
if __name__=='__main__':main()
