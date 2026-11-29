"""I98 compact curation of closed existing-data reductions; no new simulation."""
from pathlib import Path
import hashlib,json,shutil,tarfile
from datetime import datetime,timezone
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent;DOC=ROOT/'docs/iterations/2026-11-29/sideways-command-audit'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
 with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main():
 evidence=DOC/'evidence';evidence.mkdir(exist_ok=False);files={}
 for p in sorted(HERE.rglob('*')):
  if not p.is_file() or '__pycache__' in p.parts or '.pytest_cache' in p.parts:continue
  rel=p.relative_to(HERE)
  if p.name in ['N_control_rows.json','R_control_rows.json']:continue
  dst=evidence/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst);assert bind(dst)==bind(p);files[str(dst.relative_to(DOC))]=bind(dst)
 reg=json.loads((HERE/'registered_stage02/registration.json').read_text());source={}
 for name,expected in reg['source'].items():
  p=ROOT/name;assert bind(p)==expected;source[name]=p
 source[str(Path(__file__).relative_to(ROOT))]=Path(__file__)
 for name,expected in reg['inputs'].items():
  p=ROOT/name
  if p.name=='model.xml':assert bind(p)==expected;source['input_model_snapshot/'+name]=p
 archive=DOC/'exact_sources.tar.gz';members={name:bind(p) for name,p in source.items()}
 with tarfile.open(archive,'w:gz') as t:
  for name,p in source.items():t.add(p,arcname=name,recursive=False)
 with tarfile.open(archive,'r:gz') as t:
  allfiles=[m for m in t.getmembers() if m.isfile()];assert len(allfiles)==len(members)
  for m in allfiles:
   data=t.extractfile(m).read();assert dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())==members[m.name]
 files[archive.name]=bind(archive)
 save(DOC/'source_manifest.json',dict(files=members,scope='Exact I98 registered reduction source+tests/dependencies, later curation source and bound original mirrorXML snapshots. Only kinematics/COM-position/Jacobian calculations; no solver/dynamics replay. Models may require original external asset paths. I95/I91 raw physics inputs remain in original archives/paths bound by registration.'))
 save(DOC/'manifest.json',dict(iteration='I-98',files=files))
 save(DOC/'curation_receipt.json',dict(iteration='I-98',client_date='2026-11-29',utc=datetime.now(timezone.utc).isoformat(),source=dict(path=str(Path(__file__).relative_to(ROOT)),**bind(Path(__file__))),files=len(files),compact_bytes=sum(x['bytes'] for x in files.values()),source_archive=dict(path=archive.name,**bind(archive),regular_members=len(members),all_member_hashes_verified=True),full_local_reduction_root=str(HERE.relative_to(ROOT)),excluded_local_dense_rows=['completed_stage01/N_control_rows.json','completed_stage01/R_control_rows.json'],boundary='No new physics; this audit reuses original I95straightN/R and I91N. Copies report/control+forceCSVs/figure/source/registrations and syntheticfixturefailure. All raw contact rows were analyzed, including zero-normal nonzero-tangent and rejected records. Contactforces on wheel are world-frame lastsolve samples; integral force*1ms is not exact solver impulse or isolated actuator causal effect.'))
 print(json.dumps(dict(files=len(files),compact_bytes=sum(x['bytes'] for x in files.values()),source_archive=bind(archive),source_members=len(members))))
if __name__=='__main__':main()
