"""Later I113 evidence preservation; execute only after final root curation GO."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,tarfile
ROOT=Path(__file__).resolve().parents[2];BASE=ROOT/'results/baseline_demonstration_suite_20261129'

def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(p):return json.loads(Path(p).read_text())
def regular_files(root):return [p for p in sorted(root.rglob('*')) if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc']
def verify_tar(p,inventory):
 with tarfile.open(p,'r:gz') as tar:
  members=[m for m in tar.getmembers() if m.isfile()]
  if len(members)!=len(inventory) or {m.name for m in members}!=set(inventory):raise AssertionError('Archive member inventory differs')
  for member in members:
   h=hashlib.sha256()
   with tar.extractfile(member) as f:
    for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
   if member.size!=inventory[member.name]['bytes'] or h.hexdigest()!=inventory[member.name]['sha256']:raise AssertionError('Archive member differs: '+member.name)
 return len(members)
def normalized(values):
 result={}
 for name,digest in values.items():
  value=bind(ROOT/name)
  if value['sha256']!=digest:raise AssertionError('Frozen source/input changed: '+name)
  result[name]=value
 return result

def later_registration_scope():
 """Find later consumer bindings without calling them physics preregistration."""
 receipts={};hashes=set();metadata={}
 for path in sorted(BASE.rglob('*.json')):
  rel=path.relative_to(BASE)
  if 'source' in rel.parts or path.stat().st_size>1024*1024:continue
  analysis=rel.parts[0]=='analysis'
  later_assembly=rel.parts[:2]==('verification','completed_stage01') and path.name.startswith('registered_before')
  if not(analysis or later_assembly):continue
  metadata[str(path.relative_to(ROOT))]=bind(path)
  if path.name!='registration.json' and not path.name.startswith('registered_before'):continue
  value=load(path);receipts[str(path.relative_to(ROOT))]=dict(**bind(path),scope=value.get('scope','Later consumer/source/input receipt.'))
  candidates=[]
  for key in ['sources','source','wrapper_source','runtime_source','frozen_source']:
   group=value.get(key,{})
   if isinstance(group,dict):
    if isinstance(group.get('sha256'),str):candidates.append(group)
    else:candidates.extend(v for v in group.values() if isinstance(v,dict))
  for item in candidates:
   if isinstance(item.get('sha256'),str):hashes.add(item['sha256'])
  if isinstance(value.get('runtime_source_sha256'),str):hashes.add(value['runtime_source_sha256'])
 return receipts,hashes,metadata

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--protocol',type=Path,default=BASE/'protocol/frozen_stage01/protocol.json')
 p.add_argument('--campaign-seal',type=Path,default=BASE/'campaign/outputs_sealed.json')
 p.add_argument('--primary',type=Path,default=BASE/'evaluation/completed_stage01/report.json')
 p.add_argument('--independent',type=Path,default=BASE/'verification/completed_stage01/report.json')
 p.add_argument('--comparison',type=Path,default=BASE/'verification/comparison_stage01/report.json')
 p.add_argument('--publication-manifest',type=Path,default=BASE/'publication/final_manifest.json')
 p.add_argument('--publication-qa',type=Path,default=BASE/'publication/qa_stage01/report.json')
 p.add_argument('--output',type=Path,default=ROOT/'docs/iterations/2026-11-29/baseline-demonstration-suite')
 p.add_argument('--raw-archive',type=Path,default=ROOT/'results/I113-baseline-demonstrations-full-evidence-20261129.tar.gz')
 a=p.parse_args();protocol=a.protocol.resolve();d=load(protocol)
 if d.get('iteration')!='I-113':raise ValueError('Frozen I113 protocol required')
 sources,inputs=normalized(d['source_sha256']),normalized(d['input_sha256']);jobs={j['job_id']:j for j in d['runner_settings']['jobs']};wanted=set(jobs)
 closures={name:path.resolve() for name,path in [('campaign_seal',a.campaign_seal),('primary',a.primary),('independent',a.independent),('comparison',a.comparison),('publication',a.publication_manifest),('publication_qa',a.publication_qa)]};reports={name:load(path) for name,path in closures.items()}
 for name in ['primary','independent']:
  r=reports[name]
  if r.get('iteration')!='I-113' or set(r.get('cases',{}))!=wanted or r.get('case_count')!=9 or not r.get('full_nine_case_suite'):raise ValueError('All nine retained cases required in '+name)
  if len(r.get('lead_I109_all50_exact',{}))!=50 or not all(r['lead_I109_all50_exact'].values()):raise ValueError('Exact leadall50 proof required')
 if not reports['independent'].get('all_selected_integrity_pass') or not reports['comparison'].get('all_agree'):raise ValueError('Closed independent integrity/comparison agreement required')
 qa=reports['publication_qa']
 if qa.get('passed') is not True and qa.get('result')!='PASS':raise ValueError('Closed successful media/reading QA required')
 publication=reports['publication'];members=publication.get('files',{})
 if not members or not any(Path(name).suffix.lower()=='.pdf' for name in members):raise ValueError('Final publication manifest must bind the findings PDF')
 if sum(Path(name).suffix.lower()=='.mp4' for name in members)<6:raise ValueError('All six full/goalroute comparison videos must be bound')
 for name,expected in members.items():
  candidates={path.resolve() for path in [ROOT/name,BASE/name,closures['publication'].parent/name]};matches=[path for path in candidates if path.is_relative_to(BASE) and path.is_file() and bind(path)==expected]
  if len(matches)!=1:raise ValueError('Publication manifest member changed: '+name)
 seal=reports['campaign_seal'];campaign=closures['campaign_seal'].parent
 if set(seal['jobs'])!=wanted or not seal['all_predeclared_cases_retained'] or not seal['no_retries']:raise ValueError('Allnine closed no-retry campaign cases required')
 for name,expected in seal['files'].items():
  if bind(campaign/name)!=expected:raise ValueError('Sealed scientific artifact changed: '+name)
 outcomes={}
 for case,job in jobs.items():
  folder=campaign/case;r=load(folder/'outcome.json');exit=load(campaign/'processes'/case/'observed_exit.json')
  if not(r['iteration']=='I-113' and r['job']==job and r['recording_saved'] and r['integrity_passed'] and r['source_inputs_unchanged'] and r['native_output_policy_unchanged'] and r['completion_is_not_acceptance'] and r['no_default_change'] and r['protocol_sha256']==bind(protocol)['sha256'] and exit['actual_observed_exit_code']==0):raise ValueError('Correctly bound closed native episode required: '+case)
  if not r['physical_horizon_reached'] and not r['physical_failure']:raise ValueError('Early scientific termination needs its retained failure reason')
  if case=='flat_straight_N' and not(r['physical_horizon_reached'] and r['lead_I109_all50_exact']):raise ValueError('Lead mustfinish withall50parity')
  outcomes[case]=r
 out=a.output.resolve();raw=a.raw_archive.resolve()
 if out.is_relative_to(BASE) or raw.is_relative_to(BASE):raise ValueError('Curation outputs must be outside experiment BASE')
 targets=[out/'evidence',out/'manifest.json',out/'source_manifest.json',out/'curation_registration.json',out/'curation_receipt.json',out/'exact_sources.tar.gz',raw]
 if any(path.exists() for path in targets):raise FileExistsError('Prior curation immutable; use distinct stage/destination')
 original=regular_files(BASE);inventory={str(path.relative_to(ROOT)):bind(path) for path in original};external={name:value for name,value in inputs.items() if not (ROOT/name).resolve().is_relative_to(BASE)};setup_files=[*regular_files(Path(__file__).resolve().parent/'failed_stage01'),Path(__file__).resolve()];setup_inventory={str(path.relative_to(ROOT)):bind(path) for path in setup_files};raw_inventory={**inventory,**external,**setup_inventory}
 out.mkdir(parents=True,exist_ok=True);save(out/'curation_registration.json',dict(iteration='I-113',utc=datetime.now(timezone.utc).isoformat(),curator=bind(Path(__file__)),executed_protocol=dict(path=str(protocol.relative_to(ROOT)),**bind(protocol)),closures={name:dict(path=str(path.relative_to(ROOT)),**bind(path)) for name,path in closures.items()},raw_existing_files=inventory,external_registered_inputs=external,supplemental_curation_setup_history=setup_inventory,
  scope='Closed data/source/media preservation only. Physical completion and all12 application gates remain separate. Earlyfalls/setup failures retained. No controller/default adoption, new episode, alteration of prior archives, or modification of root README/global docs.'))
 evidence=out/'evidence';evidence.mkdir();selected=[];allowed={'.json','.png','.pdf','.md','.py','.txt','.log','.diff','.sh','.yaml'};always=set(closures.values())|{protocol}
 for source in original:
  rel=source.relative_to(BASE)
  if source.suffix.lower() not in allowed or (source.stat().st_size>2*1024*1024 and source not in always):continue
  if 'source' in rel.parts:continue
  if source.suffix=='.py' and (len(rel.parts)>2 or rel.parts[0]=='curation_development'):continue
  target=evidence/rel;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
  if bind(target)!=inventory[str(source.relative_to(ROOT))]:raise AssertionError('Compact evidence differs')
  selected.append(target)
 for source in setup_files:
  rel=source.relative_to(Path(__file__).resolve().parent);target=evidence/'later_curation_setup'/rel;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
  if bind(target)!=setup_inventory[str(source.relative_to(ROOT))]:raise AssertionError('Curation setup evidence copy differs')
  selected.append(target)
 archive=out/'exact_sources.tar.gz';source_inventory={};duplicates={};later_receipts,later_hashes,later_metadata=later_registration_scope()
 with tarfile.open(archive,'x:gz',compresslevel=6) as tar:
  for name,expected in sorted(sources.items()):
   source=protocol.parent/'source'/name
   if not source.is_file() or bind(source)!=expected:raise AssertionError('Frozen executed source differs: '+name)
   member='registered_executed_source/'+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=expected
  for name,expected in sorted(inputs.items()):
   source=ROOT/name
   if source.suffix.lower() not in {'.json','.md','.txt','.xml','.yaml'} or source.stat().st_size>1024*1024:continue
   if bind(source)!=expected:raise AssertionError('Bound small metadata changed')
   member='registered_input_metadata/'+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=expected
  for name,value in sorted(later_metadata.items()):
   source=ROOT/name;member='later_post_outcome_assessment_metadata/'+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=value
  byhash={value['sha256']:'registered_executed_source/'+name for name,value in sources.items()}
  for source in sorted(BASE.rglob('*.py')):
   if '__pycache__' in source.parts or source==Path(__file__):continue
   name=str(source.relative_to(ROOT));rel=source.relative_to(BASE)
   if name in sources or 'protocol' in rel.parts:continue
   value=bind(source)
   if value['sha256'] in byhash:duplicates[name]=dict(**value,same_code_as=byhash[value['sha256']]);continue
   earlier=any(part.startswith(('registered_stage','contracts_stage','frozen_stage','preflight_stage','curation_development')) for part in rel.parts)
   prefix='later_registered_post_outcome_source/' if value['sha256'] in later_hashes else ('earlier_tested_or_failed_source/' if earlier else 'later_source_outside_physics_protocol/')
   member=prefix+name;tar.add(source,arcname=member,recursive=False);source_inventory[member]=value;byhash[value['sha256']]=member
  for source in setup_files:
   if source==Path(__file__).resolve():continue
   member='later_curation_setup/'+str(source.relative_to(Path(__file__).resolve().parent));tar.add(source,arcname=member,recursive=False);source_inventory[member]=bind(source)
  tar.add(Path(__file__),arcname='later_curation_source/curate.py',recursive=False);source_inventory['later_curation_source/curate.py']=bind(Path(__file__))
 source_count=verify_tar(archive,source_inventory);save(out/'source_manifest.json',dict(files=source_inventory,duplicate_code_snapshots_omitted_from_source_archive=duplicates,later_consumer_registrations=later_receipts,qualification='Whole frozen executed151source snapshot includes original INVALID metadata assessor unchanged. Later separatelyregistered post-straight metadata wrapper/equivalence audit, lossless aggregates and publication explanation/layout-only runtime sources are labeled outsidephysicalprotocol; their registrations precede ownconsumerreads, notphysicaloutcomes. Straight proof: all12checks/windows and78signalarrays unchanged by template0.30/live0.60 correction; samefixedmetadatawrapper usedremaininggroups, no metricfunction/gate edits. OriginalINVALID and allqualified reading/report stages remain compact/fullraw evidence. Byte-identical sourcecopies hashmapped; differing earlier/failed source retained. Dense/video stages and exactpaths inrawarchive. Notcomplete environmentinstallation.'))
 raw.parent.mkdir(parents=True,exist_ok=True)
 with tarfile.open(raw,'x:gz',compresslevel=6) as tar:
  for name,expected in sorted(raw_inventory.items()):
   source=ROOT/name
   if bind(source)!=expected:raise AssertionError('Study/input changed during curation: '+name)
   tar.add(source,arcname=name,recursive=False)
 raw_count=verify_tar(raw,raw_inventory);unchanged=({str(path.relative_to(ROOT)) for path in regular_files(BASE)}==set(inventory) and all(bind(ROOT/name)==value for name,value in raw_inventory.items()))
 if not unchanged:raise AssertionError('Original BASE fileinventory/bytes or external frozeninputs changed during curation')
 compact={str(path.relative_to(out)):bind(path) for path in selected};save(out/'manifest.json',dict(files=compact,local_raw_archive=dict(path=str(raw.relative_to(ROOT)),**bind(raw))))
 receipt=dict(iteration='I-113',compact_files=len(compact),compact_bytes=sum(v['bytes'] for v in compact.values()),executed_protocol_sha256=bind(protocol)['sha256'],exact_source_archive=dict(path='exact_sources.tar.gz',**bind(archive),regular_members=source_count,all_member_hashes_verified=True),full_local_archive=dict(path=str(raw.relative_to(ROOT)),**bind(raw),regular_members=raw_count,all_member_hashes_verified=True),supplemental_curation_setup_files=len(setup_inventory),external_registered_input_files=len(external),external_registered_input_bytes=sum(v['bytes'] for v in external.values()),raw_existing_files_unchanged=unchanged,root_readme_untouched=True,
  scientific_cases={case:dict(physical_horizon_reached=r['physical_horizon_reached'],physical_failure=r['physical_failure'],recorded_rows=r['precision_rows'],integrity_passed=reports['independent']['cases'][case]['evidence_valid'],application_passed=reports['primary']['cases'][case]['performance_passed']) for case,r in outcomes.items()},lead_full_I109_all50_exact=True,all_nine_retained=True,completion_is_not_acceptance=True,no_controller_or_default_change=True,no_new_physics_in_curation=True)
 save(out/'curation_receipt.json',receipt);print(json.dumps(receipt,indent=2))
if __name__=='__main__':main()
