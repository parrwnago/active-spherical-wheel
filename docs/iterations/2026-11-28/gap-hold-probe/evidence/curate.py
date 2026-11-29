"""Preserve I94 physics/source/media stages and a compact review copy."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import shutil
import tarfile
import zipfile

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
DOC=ROOT/'docs/iterations/2026-11-28/gap-hold-probe'
VIDEO=HERE/'publication/posthoc_tail_stage02/gap_native_vs_hold_release_27_45s_1x_posthoc.mp4'


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def write(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def verify_tar(path,members):
    with tarfile.open(path,'r:gz') as t:
        files=[x for x in t.getmembers() if x.isfile()];assert len(files)==len(members)
        for m in files:
            h=hashlib.sha256();f=t.extractfile(m)
            for b in iter(lambda:f.read(1048576),b''):h.update(b)
            assert dict(bytes=m.size,sha256=h.hexdigest())==members[m.name]


def main():
    assert VIDEO.exists()
    full=sorted(p for p in HERE.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    inventory={str(p.relative_to(HERE)):binding(p) for p in full}
    write(DOC/'curation_registration.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},
        full_local_root=str(HERE.relative_to(ROOT)),files=inventory,
        scope='Preserve completed data and all superseded media stages; no new outcome reduction or physics.'))
    raw=ROOT/'results/I94-gap-hold-probe-full-evidence-20261128.tar.gz';assert not raw.exists()
    with tarfile.open(raw,'w:gz',compresslevel=6) as t:
        for p in full:t.add(p,arcname=str(p.relative_to(HERE)),recursive=False)
    verify_tar(raw,inventory)
    evidence=DOC/'evidence';evidence.mkdir(exist_ok=False)
    selected={}
    allowed={'.py','.json','.pdf','.png','.csv','.log','.txt'}
    for p in full:
        rel=p.relative_to(HERE);parts=rel.parts
        if 'source' in parts or 'scene' in parts or '_workspaces' in parts:continue
        if parts[0]=='campaign':
            if len(parts)>3 or (len(parts)==3 and p.name not in ['outcome.json','parity_receipt.json','capacity_before_controller.json','diagnostic_metadata.json','registered_before_physics.json','capture_receipt.json','artifact_manifest.json']):continue
        elif parts[0] not in ['analysis','verification','runner','protocol','publication'] and p.name!='curate.py':continue
        if p.suffix not in allowed:continue
        if p.name.startswith('page_') and p.suffix=='.png':continue
        if p.suffix=='.log' and p.stat().st_size>100000:continue
        if parts[0]=='publication' and p.suffix=='.md':continue
        dst=evidence/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
        assert binding(dst)==inventory[str(rel)];selected[str(dst.relative_to(DOC))]=binding(dst)
    # Include a small set of actual encoded review frames without storing movies in Git.
    for rel in ['publication/completed_stage01/decoded_0000_027.00s.jpg',
                'publication/completed_stage01/decoded_0168_035.40s.jpg',
                'publication/posthoc_tail_stage02/extended_decoded_0304_042.20s.jpg',
                'publication/posthoc_tail_stage02/extended_decoded_0360_045.00s.jpg']:
        p=HERE/rel
        if not p.exists():continue
        dst=evidence/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
        selected[str(dst.relative_to(DOC))]=binding(dst)
    sources={}
    protocol=json.loads((HERE/'protocol/frozen_stage01/protocol.json').read_text())
    for name,expected in protocol['source_sha256'].items():
        p=HERE/'protocol/frozen_stage01/source'/name
        assert binding(p)['sha256']==expected
        sources[name]=p
    for p in HERE.rglob('*.py'):
        if not any(x in p.relative_to(HERE).parts for x in ['campaign','source','scene']):sources[str(p.relative_to(ROOT))]=p
    source_archive=DOC/'exact_sources.tar.gz';source_members={name:binding(p) for name,p in sources.items()}
    with tarfile.open(source_archive,'w:gz') as t:
        for name,p in sorted(sources.items()):t.add(p,arcname=name,recursive=False)
    verify_tar(source_archive,source_members)
    write(DOC/'source_manifest.json',dict(files=source_members,scope='105 exact prephysics source members plus exact diagnostic/evaluation/media/curation sources; later media/evaluation sources are not described as physics-run sources.'))
    selected[source_archive.name]=binding(source_archive)
    write(DOC/'manifest.json',dict(iteration='I-94',relative_base='.',files=selected))
    write(DOC/'curation_receipt.json',dict(iteration='I-94',client_date='2026-11-28',
        raw_bundle=dict(path=str(raw.relative_to(ROOT)),**binding(raw),regular_members=len(inventory),all_member_sizes_hashes_verified=True),
        source_archive=dict(path='exact_sources.tar.gz',**binding(source_archive),regular_members=len(sources),all_member_sizes_hashes_verified=True),
        compact_files=len(selected),compact_bytes=sum(v['bytes'] for v in selected.values()),
        final_video=dict(path=str(VIDEO.relative_to(ROOT)),**binding(VIDEO)),
        original_registered_video='results/gap_hold_probe_20261128/publication/completed_stage01/gap_native_vs_hold_release_27_42s_1x.mp4',
        boundary='Raw bundle includes every project output/source/media stage. Original I91/legacy inputs, frozen gains/plugins and installed Gazebo environment remain required as bound in the physics protocol; older I91 evidence archive preserves shared prerequisites. No full-route or hardware claim.'))
    review=ROOT/'results/I94-gap-control-review-20261128.zip';assert not review.exists()
    review_files={'I94-gap-control-comparison-27-45s.mp4':VIDEO,
                  'I94-gap-hold-findings.pdf':HERE/'analysis/findings_stage01/I94-gap-hold-findings.pdf',
                  'README.md':DOC/'README.md','CHATGPT_CONTROL_CONTEXT.md':ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md',
                  'TEAMMATE_HANDOFF.md':ROOT/'docs/TEAMMATE_HANDOFF.md',
                  'result.json':HERE/'analysis/completed_stage01/report.json',
                  'independent.json':HERE/'verification/completed_stage01/report.json',
                  'curation_receipt.json':DOC/'curation_receipt.json'}
    review_members={name:binding(p) for name,p in review_files.items()}
    with zipfile.ZipFile(review,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for name,p in review_files.items():z.write(p,name)
        z.writestr('manifest.json',json.dumps(review_members,indent=2)+'\n')
    with zipfile.ZipFile(review) as z:
        assert z.testzip() is None
        for name,expected in review_members.items():
            data=z.read(name);assert dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())==expected
    write(DOC/'review_bundle_receipt.json',dict(path=str(review.relative_to(ROOT)),**binding(review),members=review_members,
        scope='Portable reading copy with final video/PDF/context and numeric reports. README repository-relative evidence links require repository; not a raw physics restoration archive.'))
    print(json.dumps(dict(raw_bundle=binding(raw),raw_members=len(inventory),compact_files=len(selected),source_members=len(sources),review_bundle=binding(review))))


if __name__=='__main__':main()
