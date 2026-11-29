"""Preserve I96 isolated scheduling probe, all source histories and review media.

Preparation only until root gives final-doc/closed-campaign curation GO.
`--plan-only` lists artifacts without copying. No physics or new metrics.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,tarfile,zipfile
ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
DOC=ROOT/'docs/iterations/2026-11-28/gain-branch-consistency'
RAW=ROOT/'results/I96-gain-branch-full-evidence-20261128.tar.gz'
REVIEW=ROOT/'results/I96-gain-branch-review-20261128.zip'
VIDEOS={
 'I96-native-vs-S-event100.5-106.5s-1x.mp4':HERE/'publication/event_stage01/eight_native_vs_S_event_1x.mp4',
 'I96-native-vs-S-goal123-133s-1x.mp4':HERE/'publication/goal_stage01/eight_native_vs_S_goal_1x.mp4'}
FUTURE=ROOT/'results/gap_recovery_and_reference_20261128/gap'
FUTURE_NAMES=['NEXT.md','geometry_extension.py','control_consumer_audit.py']
FUTURE_FOLDERS=['geometry_extension_stage01','control_consumer_stage01']
STILLS={
 'publication/event_stage01/decoded_0026_101.80s.jpg',
 'publication/event_stage01/decoded_0060_103.50s.jpg',
 'publication/event_stage01/decoded_0074_104.20s.jpg',
 'publication/event_stage01/decoded_0120_106.50s.jpg',
 'publication/goal_stage01/decoded_0000_123.00s.jpg',
 'publication/goal_stage01/decoded_0100_128.00s.jpg',
 'publication/goal_stage01/decoded_0200_133.00s.jpg'}
CAMPAIGN_METADATA={'outcome.json','parity_receipt.json','capacity_before_controller.json','diagnostic_metadata.json','registered_before_physics.json','capture_receipt.json','artifact_manifest.json','runner_failure.json'}


def binding(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=Path(p).stat().st_size,sha256=h.hexdigest())


def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def verify_tar(path,members):
    with tarfile.open(path,'r:gz') as archive:
        files=[m for m in archive.getmembers() if m.isfile()];assert len(files)==len(members) and len({m.name for m in files})==len(files)
        for member in files:
            h=hashlib.sha256();stream=archive.extractfile(member)
            for block in iter(lambda:stream.read(1048576),b''):h.update(block)
            assert dict(bytes=member.size,sha256=h.hexdigest())==members[member.name],member.name


def full_files():
    files={str(p.relative_to(HERE)):p for p in sorted(HERE.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}
    future=[]
    for name in FUTURE_NAMES:
        p=FUTURE/name
        if p.is_file():future.append(p)
    for name in FUTURE_FOLDERS:
        future.extend(p for p in sorted((FUTURE/name).rglob('*')) if p.is_file())
    for p in future:files[f'futurework_after_I95/gap/{p.relative_to(FUTURE)}']=p
    return files


def compact(files):
    selected={};allowed={'.py','.json','.pdf','.png','.csv','.log','.txt','.md'}
    groups={'analysis','verification','runner','protocol','publication','feature','futurework_after_I95','curation_setup_stage01','curation_development'}
    for rel,p in files.items():
        parts=Path(rel).parts
        if any(x in parts for x in ['source','scene','child','_workspaces','__pycache__']):continue
        if rel in STILLS:selected[rel]=p;continue
        if p.suffix not in allowed:continue
        if p.name.startswith('page_') and p.suffix=='.png':continue
        if p.suffix=='.log' and p.stat().st_size>100000:continue
        if parts[0].startswith('campaign'):
            if len(parts)>3 or (len(parts)==3 and p.name not in CAMPAIGN_METADATA):continue
        elif parts[0] not in groups and p.name!='curate.py':continue
        selected[rel]=p
    return selected


def source_files(files):
    sources={};stages=[]
    for protocol_path in sorted((HERE/'protocol').glob('frozen_stage*/protocol.json')):
        stage=protocol_path.parent.name;protocol=json.loads(protocol_path.read_text());stages.append(stage)
        sources[f'physics/{stage}/protocol.json']=protocol_path
        for name,expected in protocol['source_sha256'].items():
            p=protocol_path.parent/'source'/name;assert binding(p)['sha256']==expected,(stage,name)
            sources[f'physics/{stage}/source/{name}']=p
    assert stages==['frozen_stage01']
    for rel,p in files.items():
        parts=Path(rel).parts
        if p.suffix not in {'.py','.json','.md'} or any(x in parts for x in ['source','scene','child','__pycache__']):continue
        if parts[0].startswith('campaign'):continue
        if p.suffix=='.json' and p.name not in {'settings.json','definitions.json'}:continue
        sources[f'later_development_or_futurework/{rel}']=p
    return sources,stages


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--plan-only',action='store_true');args=parser.parse_args()
    full=full_files();chosen=compact(full);sources,stages=source_files(full)
    if args.plan_only:
        print(json.dumps(dict(physics_run=False,copying_done=False,raw_members=len(full),compact_files=len(chosen),compact_input_bytes=sum(p.stat().st_size for p in chosen.values()),source_members=len(sources),physics_stages=stages,futurework_files=sum(name.startswith('futurework_after_I95/') for name in full)),indent=2));return
    assert DOC.is_dir() and not RAW.exists() and not REVIEW.exists()
    pdfs=list((HERE/'analysis/findings_stage01').glob('I96*.pdf'));assert len(pdfs)==1
    reading={pdfs[0].name:pdfs[0],'README.md':DOC/'README.md','CHATGPT_CONTROL_CONTEXT.md':ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md','TEAMMATE_HANDOFF.md':ROOT/'docs/TEAMMATE_HANDOFF.md'}
    if (DOC/'COMPLETED.md').is_file():reading['COMPLETED.md']=DOC/'COMPLETED.md'
    assert all(p.is_file() for p in [*reading.values(),*VIDEOS.values()]) and STILLS.issubset(chosen)
    inventory={rel:binding(p) for rel,p in full.items()}
    write(DOC/'curation_registration.json',dict(iteration='I-96',utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},full_local_root=str(HERE.relative_to(ROOT)),files=inventory,reading_inputs={name:binding(p) for name,p in reading.items()},futurework='futurework_after_I95/ contains later saved-log gap geometry/control-consumer audits and NEXT note, written after the I95 archive; these are not I96 physical interventions or new gap physics.',scope='All prephysics prototype/timebookkeeping and postlaunch primary evaluator nested-field corrections retained under original stage names. No new physics or outcome reduction.'))
    with tarfile.open(RAW,'w:gz',compresslevel=6) as archive:
        for rel,p in full.items():archive.add(p,arcname=rel,recursive=False)
    verify_tar(RAW,inventory)
    evidence=DOC/'evidence';evidence.mkdir(exist_ok=False);selected={}
    for rel,p in chosen.items():
        dst=evidence/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
        assert binding(dst)==inventory[rel];selected[str(dst.relative_to(DOC))]=binding(dst)
    source_archive=DOC/'exact_sources.tar.gz';assert not source_archive.exists();source_members={name:binding(p) for name,p in sources.items()}
    with tarfile.open(source_archive,'w:gz',compresslevel=6) as archive:
        for name,p in sorted(sources.items()):archive.add(p,arcname=name,recursive=False)
    verify_tar(source_archive,source_members)
    write(DOC/'source_manifest.json',dict(files=source_members,physics_stages=stages,scope='physics/ contains every exact source member bound before I96 physics. later_development_or_futurework/ retains both feature stage01 and timebookkeeping-corrected stage02, registered postlaunch evaluator stage02 nested-field correction, diagnostic/media/curation sources, and later I95 saved-log futurework. Those later artifacts are not described as original physical-run source. Shared original I91 inputs/environment remain separately required.'))
    selected[source_archive.name]=binding(source_archive)
    write(DOC/'manifest.json',dict(iteration='I-96',relative_base='.',files=selected))
    write(DOC/'curation_receipt.json',dict(iteration='I-96',client_date='2026-11-28',raw_bundle=dict(path=str(RAW.relative_to(ROOT)),**binding(RAW),regular_members=len(inventory),all_member_sizes_hashes_verified=True),source_archive=dict(path=source_archive.name,**binding(source_archive),regular_members=len(sources),all_member_sizes_hashes_verified=True),compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in selected.values()),videos={name:dict(path=str(p.relative_to(ROOT)),**binding(p)) for name,p in VIDEOS.items()},boundary='Two valid full133s processes plus preserved externally interrupted S attempt/retry receipts; isolated time-gated gain-scheduling causal probe, no default/adoption claim. Physical solved contacts diagnostic-only. Rawarchive preserves original and corrected evaluator/source stages; later futurework is qualified separately. No fullhardware/environment restoration promise.'))
    review_files={**VIDEOS,**reading,'curation_receipt.json':DOC/'curation_receipt.json'}
    for name,p in [('primary.json',HERE/'analysis/completed_stage01/report.json'),('independent.json',HERE/'verification/completed_stage01/report.json')]:
        assert p.is_file();review_files[name]=p
    review_members={name:binding(p) for name,p in review_files.items()}
    with zipfile.ZipFile(REVIEW,'w',compression=zipfile.ZIP_DEFLATED) as archive:
        for name,p in review_files.items():archive.write(p,name)
        archive.writestr('manifest.json',json.dumps(review_members,indent=2)+'\n')
    with zipfile.ZipFile(REVIEW) as archive:
        assert archive.testzip() is None
        for name,expected in review_members.items():
            data=archive.read(name);assert dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())==expected
    for name,p in reading.items():assert binding(p)==review_members[name]
    for rel,p in full.items():assert binding(p)==inventory[rel]
    write(DOC/'review_bundle_receipt.json',dict(path=str(REVIEW.relative_to(ROOT)),**binding(REVIEW),members=review_members,scope='Portable reading copy with bothfixedwindowMP4/PDF/context/notes/numericreports. Repository-relative evidence links require repository; rawarchive is separate.'))
    print(json.dumps(dict(raw_bundle=binding(RAW),raw_members=len(inventory),compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in selected.values()),source_members=len(sources),review_bundle=binding(REVIEW))))

if __name__=='__main__':main()
