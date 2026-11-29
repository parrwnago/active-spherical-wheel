"""Later I112 preservation only; execute after root GO and final PDF QA closure."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,tarfile
BASE=Path(__file__).resolve().parent;ROOT=BASE.parents[1]

def binding(path):
 p=Path(path);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def write(path,value):
 path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(path):return json.loads(Path(path).read_text())
def files(root):return [p for p in sorted(root.rglob('*')) if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc']
def verify_tar(path,inventory):
 with tarfile.open(path,'r:gz') as tar:
  members=[m for m in tar.getmembers() if m.isfile()]
  if len(members)!=len(inventory) or {m.name for m in members}!=set(inventory):raise AssertionError('Archive inventory mismatch')
  for m in members:
   h=hashlib.sha256()
   with tar.extractfile(m) as f:
    for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
   if m.size!=inventory[m.name]['bytes'] or h.hexdigest()!=inventory[m.name]['sha256']:raise AssertionError('Archive member differs: '+m.name)
 return len(members)
def verify_map(values):
 for name,expected in values.items():
  if binding(ROOT/name)!=expected:raise AssertionError('Frozen input/source changed: '+name)
def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--protocol',type=Path,default=BASE/'protocol/frozen_stage01/registration.json')
 p.add_argument('--prediction-seal',type=Path,default=BASE/'prediction/completed_stage01/outputs_sealed.json')
 p.add_argument('--primary',type=Path,default=BASE/'evaluation/completed_stage01/report.json')
 p.add_argument('--independent',type=Path,default=BASE/'verification/completed_stage01/report.json')
 p.add_argument('--comparison',type=Path,default=BASE/'verification/comparison_stage01/report.json')
 p.add_argument('--publication-manifest',type=Path,default=BASE/'publication/final_manifest.json')
 p.add_argument('--publication-qa',type=Path,default=BASE/'publication/qa_stage01/report.json')
 p.add_argument('--output',type=Path,default=ROOT/'docs/iterations/2026-11-29/bank-model-validation')
 p.add_argument('--raw-archive',type=Path,default=ROOT/'results/I112-bank-model-validation-full-evidence-20261129.tar.gz')
 a=p.parse_args();protocol=a.protocol.resolve();d=load(protocol)
 if d.get('iteration')!='I-112':raise ValueError('Final I112 protocol required')
 verify_map(d['source']);verify_map(d['inputs'])
 closures={name:path.resolve() for name,path in [('producer_seal',a.prediction_seal),('primary',a.primary),('independent',a.independent),('comparison',a.comparison),('publication',a.publication_manifest),('publication_qa',a.publication_qa)]};reports={name:load(path) for name,path in closures.items()}
 wanted={case+'__'+mode for case in ['flat_N','bank_N'] for mode in ['short','long']}
 for label in ['primary','independent']:
  report=reports[label]
  if report.get('iteration')!='I-112' or set(report.get('conditions',{}))!=wanted:raise ValueError('All four final conditions required: '+label)
  for key,row in report['conditions'].items():
   expected=2801 if key.endswith('short') else 281
   if row['rows']!=expected or row['expected_rows']!=expected or not row['coverage_complete']:raise ValueError('All starts must remain in final report: '+key)
 if not reports['comparison'].get('all_agree'):raise ValueError('Closed independent/primary comparison must agree')
 qa=reports['publication_qa']
 if qa.get('passed') is not True and qa.get('result')!='PASS':raise ValueError('Final reading/PDF QA must be closed')
 reading=reports['publication'];members=reading.get('files',{})
 if not members or not any(Path(name).suffix=='.pdf' for name in members):raise ValueError('Final reading manifest must bind findings PDF')
 for name,expected in members.items():
  candidates={p.resolve() for p in [BASE/name,closures['publication'].parent/name]}
  matches=[p for p in candidates if p.is_relative_to(BASE) and p.is_file() and binding(p)==expected]
  if len(matches)!=1:raise ValueError('Reading manifest member changed: '+name)
 # Verify all sealed producer artifacts, including partial/failure metadata;
 # completion is distinct from dynamic accuracy/informativeness.
 seal=reports['producer_seal'];prediction_root=closures['producer_seal'].parent
 for name,expected in seal['files'].items():
  if binding(prediction_root/name)!=expected:raise ValueError('Closed producer artifact changed: '+name)
 exit_path=BASE/'protocol/prediction_observed_exit.json'
 if load(exit_path).get('actual_exit_code')!=0:raise ValueError('Observed producer process closure required')
 out=a.output.resolve();raw=a.raw_archive.resolve()
 if out.is_relative_to(BASE) or raw.is_relative_to(BASE):raise ValueError('Keep curation outputs outside experiment BASE')
 destinations=[out/'evidence',out/'manifest.json',out/'source_manifest.json',out/'curation_registration.json',out/'curation_receipt.json',out/'exact_sources.tar.gz',raw]
 if any(path.exists() for path in destinations):raise FileExistsError('Existing curation is immutable; use new stage/destination')
 original=files(BASE);inventory={str(path.relative_to(ROOT)):binding(path) for path in original}
 external={name:value for name,value in d['inputs'].items() if not (ROOT/name).resolve().is_relative_to(BASE)}
 raw_inventory={**inventory,**external}
 out.mkdir(parents=True,exist_ok=True)
 write(out/'curation_registration.json',dict(iteration='I-112',utc=datetime.now(timezone.utc).isoformat(),curator=binding(Path(__file__)),protocol=dict(path=str(protocol.relative_to(ROOT)),**binding(protocol)),closures={name:dict(path=str(path.relative_to(ROOT)),**binding(path)) for name,path in closures.items()},raw_existing_files=inventory,external_frozen_inputs=external,
  scope='Later source/evidence/archive preservation only. Root-authored README/global docs, original controller/defaults, prior campaigns and their archives are untouched. Failed/setup/development stages retained; adequacy and producer completion remain distinct.'))
 evidence=out/'evidence';evidence.mkdir();selected=[];allowed={'.json','.png','.pdf','.md','.py','.txt','.log','.diff','.sh','.yaml'};always=set(closures.values())|{protocol,exit_path}
 for source in original:
  relative=source.relative_to(BASE)
  if source.suffix.lower() not in allowed or (source.stat().st_size>2*1024*1024 and source not in always):continue
  if 'source' in relative.parts:continue
  if source.suffix=='.py' and (len(relative.parts)>2 or relative.parts[0]=='curation_development'):continue
  target=evidence/relative;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
  if binding(target)!=inventory[str(source.relative_to(ROOT))]:raise AssertionError('Compact evidence copy differs')
  selected.append(target)
 source_archive=out/'exact_sources.tar.gz';source_inventory={};duplicate_snapshots={}
 with tarfile.open(source_archive,'x:gz',compresslevel=6) as tar:
  for name,expected in sorted(d['source'].items()):
   source=protocol.parent/'source'/name
   if not source.is_file() or binding(source)!=expected:raise AssertionError('Frozen executed source differs: '+name)
   member='registered_executed_source/'+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=binding(source)
  for name,expected in sorted(d['inputs'].items()):
   source=ROOT/name
   if source.suffix.lower() not in {'.json','.md','.txt','.xml','.yaml'} or source.stat().st_size>1024*1024:continue
   if binding(source)!=expected:raise AssertionError('Frozen small metadata input changed')
   member='registered_input_metadata/'+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=binding(source)
  registered=set(d['source']);executed_by_hash={value['sha256']:name for name,value in d['source'].items()}
  for source in sorted(BASE.rglob('*.py')):
   if '__pycache__' in source.parts or source==Path(__file__):continue
   name=str(source.relative_to(ROOT))
   if name in registered or 'protocol' in source.relative_to(BASE).parts:continue
   value=binding(source)
   if value['sha256'] in executed_by_hash:
    duplicate_snapshots[name]=dict(**value,same_code_as='registered_executed_source/'+executed_by_hash[value['sha256']]);continue
   rel=source.relative_to(BASE)
   earlier=any(part.startswith(('registered_stage','contracts_stage','preflight_stage','curation_development')) for part in rel.parts)
   member=('earlier_tested_or_failed_source/' if earlier else 'later_unregistered_source/')+name
   tar.add(source,arcname=member,recursive=False);source_inventory[member]=value
  tar.add(Path(__file__),arcname='later_curation_source/curate.py',recursive=False);source_inventory['later_curation_source/curate.py']=binding(Path(__file__))
 source_count=verify_tar(source_archive,source_inventory)
 write(out/'source_manifest.json',dict(files=source_inventory,duplicate_code_snapshots_omitted_from_source_archive=duplicate_snapshots,qualification='Exact whole-protocol83source snapshot once and small bound metadata; differing earlier tested/failed or later source separately labeled. Byte-identical nested code snapshots map to the exact archived code hash here, with their original paths retained in full raw archive. Later curator not executed model source. Full external inputs/dense predictions are separate, not a complete environment installation.'))
 raw.parent.mkdir(parents=True,exist_ok=True)
 with tarfile.open(raw,'x:gz',compresslevel=6) as tar:
  for name,expected in sorted(raw_inventory.items()):
   source=ROOT/name
   if binding(source)!=expected:raise AssertionError('Input changed during curation: '+name)
   tar.add(source,arcname=name,recursive=False)
 raw_count=verify_tar(raw,raw_inventory)
 unchanged=({str(path.relative_to(ROOT)) for path in files(BASE)}==set(inventory) and all(binding(ROOT/name)==expected for name,expected in raw_inventory.items()))
 if not unchanged:raise AssertionError('Original study file set/bytes or frozen external inputs changed during curation')
 compact={str(path.relative_to(out)):binding(path) for path in selected};write(out/'manifest.json',dict(files=compact,local_raw_archive=dict(path=str(raw.relative_to(ROOT)),**binding(raw))))
 receipt=dict(iteration='I-112',compact_files=len(compact),compact_bytes=sum(value['bytes'] for value in compact.values()),protocol_sha256=binding(protocol)['sha256'],exact_source_archive=dict(path='exact_sources.tar.gz',**binding(source_archive),regular_members=source_count,all_member_hashes_verified=True),full_local_archive=dict(path=str(raw.relative_to(ROOT)),**binding(raw),regular_members=raw_count,all_member_hashes_verified=True),external_registered_input_files=len(external),external_registered_input_bytes=sum(x['bytes'] for x in external.values()),raw_existing_files_unchanged=unchanged,root_readme_untouched=True,
  primary_conditions={name:dict(status=row['status'],rows=row['rows'],coverage_complete=row['coverage_complete']) for name,row in reports['primary']['conditions'].items()},overall_model_status=reports['primary']['overall_status'],producer_observed_exit=0,completion_is_not_model_adequacy=True,no_new_Gazebo_controller_gain_or_default_change=True,
  scope='Preservation only; all failed/noninformative conditions remain visible. No implicit model/planner/gain/controller adoption.')
 write(out/'curation_receipt.json',receipt);print(json.dumps(receipt,indent=2))
if __name__=='__main__':main()
