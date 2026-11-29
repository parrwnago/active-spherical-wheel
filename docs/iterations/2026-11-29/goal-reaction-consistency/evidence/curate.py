"""Preserve every I105 stage, exact tested sources and a compact reading copy.

Run only after root explicitly closes documentation/PDF inputs. This script does
not simulate, recompute metrics, or select successful outcomes. `--plan-only`
prints the proposed compact inventory without copying or archiving anything.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,tarfile,zipfile
ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
DOC=ROOT/'docs/iterations/2026-11-29/goal-reaction-consistency'
RAW=ROOT/'results/I105-goal-reaction-consistency-full-evidence-20261129.tar.gz'
REVIEW=ROOT/'results/I105-goal-reaction-consistency-review-20261129.zip'
VIDEOS={'I105-eight-H-K-L-goal-1x.mp4':HERE/'publication/completed_stage01/eight_H_K_L_goal_1x.mp4','I105-native-vs-L-full133s-2x.mp4':HERE/'publication/full_stage01/eight_N_L_full_2x.mp4'}
STILLS={'publication/full_stage01/decoded_0270_027.00s.jpg', 'publication/completed_stage01/decoded_0200_130.00s.jpg', 'publication/full_stage01/decoded_1230_123.00s.jpg', 'publication/completed_stage01/decoded_0000_120.00s.jpg', 'publication/completed_stage01/decoded_0060_123.00s.jpg', 'publication/completed_stage01/decoded_0075_123.75s.jpg', 'publication/completed_stage01/decoded_0065_123.25s.jpg', 'publication/full_stage01/decoded_1330_133.00s.jpg', 'publication/full_stage01/decoded_0354_035.40s.jpg', 'publication/completed_stage01/decoded_0260_133.00s.jpg', 'publication/full_stage01/decoded_0000_000.00s.jpg', 'publication/full_stage01/decoded_0422_042.20s.jpg'}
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
        files=[m for m in archive.getmembers() if m.isfile()]
        assert len(files)==len(members) and len({m.name for m in files})==len(files)
        for member in files:
            h=hashlib.sha256();stream=archive.extractfile(member)
            for block in iter(lambda:stream.read(1048576),b''):h.update(block)
            assert dict(bytes=member.size,sha256=h.hexdigest())==members[member.name],member.name


def compact(full):
    selected=[];allowed={'.py','.json','.pdf','.png','.csv','.log','.txt','.md'}
    groups={'analysis','verification','evaluation','runner','protocol','publication','feature','curation_setup_stage01','curation_development','shadow'}
    for p in full:
        rel=p.relative_to(HERE);parts=rel.parts
        if any(x in parts for x in ['source','scene','child','_workspaces','__pycache__']):continue
        if str(rel) in STILLS:selected.append(p);continue
        if p.suffix not in allowed:continue
        if p.name.startswith('page_') and p.suffix=='.png':continue
        if p.suffix=='.log' and p.stat().st_size>100000:continue
        if parts[0].startswith('campaign'):
            if len(parts)>3 or (len(parts)==3 and p.name not in CAMPAIGN_METADATA):continue
        elif parts[0] not in groups and p.name not in ['curate.py','COMPLETED.md']:continue
        selected.append(p)
    return selected


def source_files():
    sources={};stages=[]
    for protocol_path in sorted((HERE/'protocol').glob('frozen_stage*/protocol.json')):
        stage=protocol_path.parent.name;protocol=json.loads(protocol_path.read_text());stages.append(stage)
        sources[f'registered_intended_physics/{stage}/protocol.json']=protocol_path
        for name,expected in protocol['source_sha256'].items():
            p=protocol_path.parent/'source'/name;assert binding(p)['sha256']==expected,(stage,name)
            sources[f'registered_intended_physics/{stage}/source/{name}']=p
    assert stages, 'No frozen physics protocol found'
    # Additional snapshots retain their explicit local names. These later
    # diagnostic/media and development sources are not physics-source claims.
    for p in HERE.rglob('*'):
        if not p.is_file() or p.suffix not in {'.py','.json','.md'}:continue
        rel=p.relative_to(HERE)
        if any(x in rel.parts for x in ['source','scene','child','__pycache__']):continue
        if rel.parts[0].startswith('campaign'):continue
        if p.suffix=='.json' and p.name not in {'settings.json','definitions.json'}:continue
        sources[f'later_or_development/{rel}']=p
    return sources,stages


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--plan-only',action='store_true');parser.add_argument('--pdf',type=Path);args=parser.parse_args()
    full=sorted(p for p in HERE.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    chosen=compact(full);sources,stages=source_files()
    if args.plan_only:
        print(json.dumps(dict(physics_run=False,copying_done=False,raw_members=len(full),compact_files=len(chosen),compact_input_bytes=sum(p.stat().st_size for p in chosen),source_members=len(sources),frozen_stages=stages,expected_reading_inputs=[str(p.relative_to(ROOT)) for p in [*VIDEOS.values(),DOC/'README.md',ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md',ROOT/'docs/TEAMMATE_HANDOFF.md']]),indent=2));return
    assert DOC.is_dir() and not RAW.exists() and not REVIEW.exists()
    assert args.pdf is not None and args.pdf.is_file()
    PDF=args.pdf.resolve()
    assert STILLS.issubset({str(p.relative_to(HERE)) for p in chosen})
    reading={PDF.name:PDF,'README.md':DOC/'README.md','CHATGPT_CONTROL_CONTEXT.md':ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md','TEAMMATE_HANDOFF.md':ROOT/'docs/TEAMMATE_HANDOFF.md'}
    if (DOC/'COMPLETED.md').is_file():reading['COMPLETED.md']=DOC/'COMPLETED.md'
    assert all(p.is_file() for p in [*reading.values(),*VIDEOS.values()])
    inventory={str(p.relative_to(HERE)):binding(p) for p in full}
    write(DOC/'curation_registration.json',dict(iteration='I-105',utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},full_local_root=str(HERE.relative_to(ROOT)),files=inventory,reading_inputs={name:binding(p) for name,p in reading.items()},scope='All failed/setup/implemented/completed/source/media stages retained; no new physics or outcome reduction.'))
    with tarfile.open(RAW,'w:gz',compresslevel=6) as archive:
        for p in full:archive.add(p,arcname=str(p.relative_to(HERE)),recursive=False)
    verify_tar(RAW,inventory)
    evidence=DOC/'evidence';evidence.mkdir(exist_ok=False);selected={}
    for p in chosen:
        rel=p.relative_to(HERE);dst=evidence/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
        assert binding(dst)==inventory[str(rel)];selected[str(dst.relative_to(DOC))]=binding(dst)
    source_archive=DOC/'exact_sources.tar.gz';assert not source_archive.exists();source_members={name:binding(p) for name,p in sources.items()}
    with tarfile.open(source_archive,'w:gz',compresslevel=6) as archive:
        for name,p in sorted(sources.items()):archive.add(p,arcname=name,recursive=False)
    verify_tar(source_archive,source_members)
    completed_outcomes=[q for q in HERE.glob('campaign*/eight_p090_L/outcome.json') if json.loads(q.read_text()).get('integrity_passed')]
    assert len(completed_outcomes)==1,'Require one formally closed scientific L episode'
    executed=json.loads(completed_outcomes[0].read_text())['protocol_sha256']
    stage_execution={stage:('executed_by_closed_scientific_L_episode' if binding(HERE/'protocol'/stage/'protocol.json')['sha256']==executed else 'zero_physics_setup_failure_intended_launch_only' if stage=='frozen_stage01' else 'preserved_registration_not_used_by_this_closed_episode') for stage in stages}
    assert sum(x=='executed_by_closed_scientific_L_episode' for x in stage_execution.values())==1
    write(DOC/'source_manifest.json',dict(files=source_members,registered_stages=stages,stage_execution_status=stage_execution,closed_outcome=dict(path=str(completed_outcomes[0].relative_to(HERE)),**binding(completed_outcomes[0])),scope='registered_intended_physics/ preserves every exact source registration. Execution status names the registration actually used by the closed scientific L episode; unexecuted registrations never claim physical execution. Preserved earlier source/development stages remain separately qualified. later_or_development/ is separately qualified. Shared original baseline/terrain/environment inputs remain required.'))
    selected[source_archive.name]=binding(source_archive)
    write(DOC/'manifest.json',dict(iteration='I-105',relative_base='.',files=selected))
    write(DOC/'curation_receipt.json',dict(iteration='I-105',client_date='2026-11-29',raw_bundle=dict(path=str(RAW.relative_to(ROOT)),**binding(RAW),regular_members=len(inventory),all_member_sizes_hashes_verified=True),source_archive=dict(path=source_archive.name,**binding(source_archive),regular_members=len(sources),all_member_sizes_hashes_verified=True),compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in selected.values()),videos={name:dict(path=str(p.relative_to(ROOT)),**binding(p)) for name,p in VIDEOS.items()},boundary='One newL133s episode; sealedN/H/J/K reusedfromI99/I103/I104, not extra runs. LbaseisK plus declared feedback-private free-shell velocity references; bank unchanged but effective feedback columns attenuated. Originalfreeheadingfalse separatefromdeclaredprivate-goalpolicyvalidity. No shellspeed/momentum/stabilityguarantee. Baseline independentmetrics reused after exacthash/window/threshold checks, no repeatedbaseline analysis counts. All exact prephysics stages, setup corrections and later qualified diagnostic/media implementations retained. Completion is separate from acceptance; no adoption/default changes. See original registrations for actual chronology; later media/verification sources are not claimed prephysics. Contact pressure is simulator diagnostic-only. Full raw archive includes failed media/setup stages; no full hardware/environment restoration promise.'))
    review_files={**VIDEOS,**reading,'curation_receipt.json':DOC/'curation_receipt.json'}
    review_files['primary.json']=HERE/'evaluation/completed_stage01/report.json'
    review_files['independent.json']=HERE/'verification/completed_stage02/report.json'
    review_members={name:binding(p) for name,p in review_files.items()}
    with zipfile.ZipFile(REVIEW,'w',compression=zipfile.ZIP_DEFLATED) as archive:
        for name,p in review_files.items():archive.write(p,name)
        archive.writestr('manifest.json',json.dumps(review_members,indent=2)+'\n')
    with zipfile.ZipFile(REVIEW) as archive:
        assert archive.testzip() is None
        for name,expected in review_members.items():
            data=archive.read(name);assert dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())==expected
    for name,p in reading.items():assert binding(p)==review_members[name]
    for name,p in inventory.items():assert binding(HERE/name)==p
    write(DOC/'review_bundle_receipt.json',dict(path=str(REVIEW.relative_to(ROOT)),**binding(REVIEW),members=review_members,scope='Portable reading copy with finalMP4/PDF/context/completednotes/numericreports. Repository-relative evidence links still require repository; rawarchive is separate.'))
    print(json.dumps(dict(raw_bundle=binding(RAW),raw_members=len(inventory),compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in selected.values()),source_members=len(sources),review_bundle=binding(REVIEW))))

if __name__=='__main__':main()
