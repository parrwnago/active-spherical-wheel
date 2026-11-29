"""I90 compact and full evidence preservation; no model or gate changes."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,tarfile
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
DEST=ROOT/'docs/iterations/2026-11-28/local-balance-response/evidence'


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True);f.write('\n')


def eligible(p):return p.is_file() and not any(x in p.parts for x in ('__pycache__','.pytest_cache'))


def tar(path,inventory):
    with tarfile.open(path,'w:gz',compresslevel=5) as t:
        for name in inventory:t.add(ROOT/name,arcname=name,recursive=False)
    seen=set()
    with tarfile.open(path) as t:
        for member in t:
            if not member.isfile():continue
            h=hashlib.sha256()
            with t.extractfile(member) as f:
                for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
            b=inventory[member.name];assert member.size==b['bytes'] and h.hexdigest()==b['sha256'],member.name
            seen.add(member.name)
    assert seen==set(inventory)
    return len(seen)


def raw():
    out=BASE/'curation/raw_evidence_stage01';out.mkdir(exist_ok=False)
    reg=json.loads((BASE/'protocol/frozen_stage02/registration.json').read_text())
    deps={ROOT/name for group in ('source_sha256','input_sha256') for name in reg[group]}
    deps.add(ROOT/'AGENTS.md')
    paths={p.resolve() for p in BASE.rglob('*') if eligible(p) and out not in p.parents};paths.update(p.resolve() for p in deps)
    inventory={str(p.relative_to(ROOT)):binding(p) for p in sorted(paths)}
    save(out/'inventory.json',dict(iteration='I-90',files=inventory))
    save(out/'external_prerequisites.json',dict(files={str(p.relative_to(ROOT)):binding(p) for p in sorted(deps) if BASE not in p.parents},scope='Original paths; installed environments separate.'))
    archive=out/'i90_full_evidence.tar.gz';n=tar(archive,inventory)
    save(out/'verification.json',dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),regular_members=n,archive=binding(archive),every_member_size_and_SHA_verified=True,scope='Both setup stages, closed predictions/assessments and exact original-path model/data/source prerequisites.'))
    print(json.dumps(dict(archive=str(archive.relative_to(ROOT)),regular_members=n,**binding(archive))))


def compact():
    DEST.mkdir(parents=True,exist_ok=False);selected=[]
    for folder in ('prediction','evaluation','verification','protocol','curation'):
        for p in (BASE/folder).rglob('*'):
            if not eligible(p) or 'source' in p.relative_to(BASE).parts:continue
            if p.suffix in ('.py','.json','.md','.log','.pdf','.png'):selected.append(p)
    files={}
    for p in sorted(set(selected)):
        rel=p.relative_to(BASE);dest=DEST/rel;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(p.read_bytes());assert binding(dest)==binding(p)
        files[str(rel)]=dict(original=str(p.relative_to(ROOT)),**binding(p))
    source=[]
    for stage in ('frozen_stage01','frozen_stage02'):
        source.extend(p for p in (BASE/'protocol'/stage/'source').rglob('*') if eligible(p))
    source.extend(p for folder in ('prediction','evaluation','verification','protocol','curation') for p in (BASE/folder).glob('*.py') if eligible(p))
    inventory={str(p.relative_to(ROOT)):binding(p) for p in sorted(set(source))}
    archive=DEST/'source-and-diagnostics.tar.gz';n=tar(archive,inventory)
    files[archive.name]=dict(original='Exact registered source stages plus final result-owned diagnostics/presentation helpers.',**binding(archive))
    save(DEST/'manifest.json',dict(iteration='I-90',files=files,source_archive_members=n,source_archive_member_bindings=inventory,scope='Compact reports/plots/PDF/source; original NPZ and model assets in the named full evidence archive.'))
    print(json.dumps(dict(compact=str(DEST.relative_to(ROOT)),files=len(files),source_members=n,manifest=binding(DEST/'manifest.json'))))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('mode',choices=['raw','compact']);args=parser.parse_args();(raw if args.mode=='raw' else compact)()
