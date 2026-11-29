"""Later I110 saved-data evidence curator; no physical simulation or scoring.

Closed original I109 inputs remain in their separately identified full archive.
This archive preserves the new audit tree and bound reusable small sources.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse, hashlib, json, shutil, tarfile
BASE=Path(__file__).resolve().parent;ROOT=BASE.parents[1]

def bound(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def write(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def files(p):return [x for x in sorted(p.rglob('*')) if x.is_file() and '__pycache__' not in x.parts and x.suffix!='.pyc']
def verify_tar(path,inventory):
 with tarfile.open(path,'r:gz') as tar:
  members=[x for x in tar.getmembers() if x.isfile()];assert len(members)==len(inventory) and {x.name for x in members}==set(inventory)
  for m in members:
   h=hashlib.sha256()
   with tar.extractfile(m) as f:
    for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
   assert {'bytes':m.size,'sha256':h.hexdigest()}==inventory[m.name],m.name
 return len(members)
def declared_paths(x):
 if isinstance(x,dict):
  for k,v in x.items():
   if isinstance(k,str) and k.startswith(('src/','scripts/','results/')):
    if isinstance(v,dict) and isinstance(v.get('sha256'),str):yield k,v['sha256']
    elif isinstance(v,str) and len(v)==64:yield k,v
   yield from declared_paths(v)
 elif isinstance(x,list):
  for v in x:yield from declared_paths(v)
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--closure',type=Path,action='append',required=True);ap.add_argument('--output',type=Path,default=ROOT/'docs/iterations/2026-11-29/bank-entry-diagnosis');a=ap.parse_args();out=a.output.resolve();raw=ROOT/'results/I110-bank-entry-diagnosis-full-evidence-20261129.tar.gz'
 destinations=[out/'evidence',out/'manifest.json',out/'curation_registration.json',out/'curation_receipt.json',out/'source_manifest.json',out/'exact_sources.tar.gz',raw];assert not any(p.exists() for p in destinations),'Never overwrite closed curation'
 scope=json.loads((BASE/'protocol/scope.json').read_text())
 for path,info in scope['bound_inputs'].items():assert bound(ROOT/path)==info,path
 closure={str(p.resolve().relative_to(ROOT)):bound(p.resolve()) for p in a.closure}
 for p in a.closure:json.loads(p.read_text())
 source_files=files(BASE);inventory={str(p.relative_to(ROOT)):bound(p) for p in source_files};out.mkdir(parents=True,exist_ok=True)
 old_receipt=ROOT/'docs/iterations/2026-11-29/simple-terrain-handoff/curation_receipt.json';old=json.loads(old_receipt.read_text());oldraw=ROOT/old['full_local_archive']['path'];assert bound(oldraw)=={k:old['full_local_archive'][k] for k in ['bytes','sha256']}
 write(out/'curation_registration.json',dict(iteration='I-110',utc=datetime.now(timezone.utc).isoformat(),curator=bound(Path(__file__)),closure=closure,inputs_unchanged=True,new_audit_files=inventory,original_input_archive=old['full_local_archive'],scope='Later evidence preservation only. No new physical run. New full archive does not duplicate original I109 dense inputs/environment.'))
 selected=[];allowed={'.json','.py','.png','.pdf','.md','.txt','.log','.diff','.patch','.sh'}
 for p in source_files:
  if p.suffix.lower() not in allowed or p.stat().st_size>2*1024*1024:continue
  q=out/'evidence'/p.relative_to(BASE);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q);assert bound(q)==bound(p);selected.append(q)
 archived_sources={};dependencies={};historical_current_mismatches=[]
 for p in source_files:
  if p.suffix=='.py':archived_sources['new_audit_tree/'+str(p.relative_to(BASE))]=p
  if p.suffix!='.json':continue
  try:d=json.loads(p.read_text())
  except (UnicodeError,json.JSONDecodeError):continue
  for name,expected in declared_paths(d):
   f=ROOT/name
   if f.suffix not in {'.py','.json','.md','.txt'} or not f.is_file() or f.stat().st_size>2*1024*1024:continue
   actual=bound(f)
   if actual['sha256']!=expected:historical_current_mismatches.append(dict(registration=str(p.relative_to(ROOT)),original_path=name,registered_sha256=expected,current_sha256=actual['sha256']));continue
   if f.is_relative_to(BASE):continue
   dependencies[name]=actual;archived_sources['reused_bound_dependency/'+name]=f
 source_archive=out/'exact_sources.tar.gz';source_manifest={name:bound(p) for name,p in sorted(archived_sources.items())}
 with tarfile.open(source_archive,'x:gz',compresslevel=6) as tar:
  for name,p in sorted(archived_sources.items()):tar.add(p,arcname=name,recursive=False)
 ns=verify_tar(source_archive,source_manifest)
 write(out/'source_manifest.json',dict(files=source_manifest,reused_dependencies=dependencies,historical_current_mismatches=historical_current_mismatches,qualification='Exact new audit source tree includes immutable stage snapshots and separately labeled reused bound dependencies; not physical-controller source of a new run. Historical source hashes may refer to earlier frozen copies; mismatched current files are never substituted. Original XML/meshes/dense arrays remain in separately bound I109 archive.'))
 with tarfile.open(raw,'x:gz',compresslevel=6) as tar:
  for p in source_files:assert bound(p)==inventory[str(p.relative_to(ROOT))];tar.add(p,arcname=str(p.relative_to(ROOT)),recursive=False)
 nr=verify_tar(raw,inventory);compact={str(p.relative_to(out)):bound(p) for p in selected};write(out/'manifest.json',dict(files=compact))
 receipt=dict(iteration='I-110',compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in compact.values()),source_archive=dict(path='exact_sources.tar.gz',**bound(source_archive),regular_members=ns,all_member_hashes_verified=True),new_audit_archive=dict(path=str(raw.relative_to(ROOT)),**bound(raw),regular_members=nr,all_member_hashes_verified=True),original_I109_input_archive=old['full_local_archive'],new_audit_files_unchanged=True,original_bound_inputs_unchanged=True,new_physical_runs=0,controller_defaults_changed=False,scope='Three reused native recordings, not three new experiments. Root README/global notes are later documentation, not registered numeric-analysis source.');write(out/'curation_receipt.json',receipt);print(json.dumps(receipt,indent=2))
if __name__=='__main__':main()
