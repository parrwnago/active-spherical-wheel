"""Preserve closed I109 evidence without changing prior trials or root README.

Run only after primary, independent and media closure. Existing destinations
are refused. This later curator is not registered physical-controller source.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1024*1024), b''):
            h.update(b)
    return h.hexdigest()


def bound(path):
    path = Path(path)
    return dict(bytes=path.stat().st_size, sha256=sha(path))


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as f:
        json.dump(value, f, indent=2, sort_keys=True)
        f.write('\n')


def regular_files(folder):
    return [p for p in sorted(folder.rglob('*')) if p.is_file()
            and '__pycache__' not in p.parts and p.suffix != '.pyc']


def verify_tar(path, files):
    with tarfile.open(path, 'r:gz') as tar:
        members = [m for m in tar.getmembers() if m.isfile()]
        if {m.name for m in members} != set(files):
            raise AssertionError('Archive members differ from registered inventory')
        for member in members:
            h = hashlib.sha256()
            with tar.extractfile(member) as f:
                for b in iter(lambda: f.read(1024*1024), b''):
                    h.update(b)
            expected = files[member.name]
            if member.size != expected['bytes'] or h.hexdigest() != expected['sha256']:
                raise AssertionError('Archive member mismatch: '+member.name)
    return len(members)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--episode', type=Path, action='append', required=True,
                        help='One closed final scientific episode path; provide all six declared jobs')
    parser.add_argument('--primary', type=Path, required=True)
    parser.add_argument('--independent', type=Path, required=True)
    parser.add_argument('--media', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=ROOT/'docs/iterations/2026-11-29/simple-terrain-handoff')
    parser.add_argument('--raw-archive', type=Path, default=ROOT/'results/I109-simple-terrain-handoff-full-evidence-20261129.tar.gz')
    args = parser.parse_args()
    output = args.output.resolve()
    raw_archive = args.raw_archive.resolve()
    protocol_path = args.protocol.resolve()
    protocol = json.loads(protocol_path.read_text())
    if protocol.get('iteration') != 'I-109':
        raise ValueError('I109 frozen executed protocol required')
    declared={job['job_id']:job for job in protocol['runner_settings']['jobs']}
    closed={}
    for supplied in args.episode:
        directory=supplied.resolve()
        outcome=json.loads((directory/'outcome.json').read_text())
        job_id=outcome.get('job_id')
        if job_id not in declared or job_id in closed:
            raise ValueError('Exactly one closed outcome for each declared I109 job required')
        job=declared[job_id]
        if not (outcome.get('iteration')=='I-109' and outcome.get('job')==job
                and outcome.get('variant')==job['variant']
                and outcome.get('recording_saved') and outcome.get('integrity_passed')
                and outcome.get('protocol_sha256')==sha(protocol_path)):
            raise ValueError('Closed correctly bound scientific outcome required: '+str(directory))
        if job['variant']=='N' and not outcome.get('native_output_policy_unchanged'):
            raise ValueError('Native output policy must remain unchanged')
        if job['variant']=='S0' and not outcome.get('initial_pair_exact'):
            raise ValueError('Same-fixture initial pair equality is required')
        closed[job_id]=dict(path=str(directory.relative_to(ROOT)),outcome=outcome)
    if set(closed)!=set(declared) or len(closed)!=6:
        raise ValueError('All six declared new simple-terrain episodes must be closed')
    closures = {name: path.resolve() for name, path in [('primary', args.primary),
                ('independent', args.independent), ('media', args.media)]}
    for name, path in closures.items():
        if not path.is_file():
            raise ValueError('Missing closed '+name+' report: '+str(path))
        json.loads(path.read_text())
    destinations = [output/'evidence', output/'manifest.json', output/'source_manifest.json',
                    output/'curation_registration.json', output/'curation_receipt.json',
                    output/'exact_sources.tar.gz', raw_archive]
    if any(p.exists() for p in destinations):
        raise FileExistsError('Use a new curation stage/destination; old artifacts are immutable')
    if raw_archive.is_relative_to(BASE) or output.is_relative_to(BASE):
        raise ValueError('Archives/docs must be outside the experiment tree')

    # This inventory is frozen before reduction/copy/archive work. It binds the
    # later curator and closure declarations separately from executed source.
    original_files = [p for p in regular_files(BASE) if 'curation' not in p.relative_to(BASE).parts]
    full_inventory = {str(p.relative_to(ROOT)): bound(p) for p in original_files}
    output.mkdir(parents=True, exist_ok=True)  # a root-authored README may already exist
    write(output/'curation_registration.json', dict(iteration='I-109',
        utc=datetime.now(timezone.utc).isoformat(), curator=bound(Path(__file__)),
        executed_protocol=dict(path=str(protocol_path.relative_to(ROOT)), **bound(protocol_path)),
        closure_reports={k:dict(path=str(p.relative_to(ROOT)), **bound(p)) for k,p in closures.items()},
        closed_scientific_episodes=closed,
        old_Mars_or_all79_parity_claim=False,
        raw_existing_files=full_inventory,
        scope='Closed source/data/media preservation only. Root-authored README and prior studies are untouched. Candidate completion and acceptance remain separate.'))

    evidence = output/'evidence'
    evidence.mkdir()
    allowed = {'.json','.png','.pdf','.md','.py','.txt','.log','.diff','.sh'}
    selected = []
    for p in original_files:
        rel = p.relative_to(BASE)
        if p.suffix.lower() not in allowed or p.stat().st_size > 2*1024*1024:
            continue
        if '_workspaces' in rel.parts:
            continue
        if 'source' in rel.parts and rel.parts[0] in ('campaign','protocol'):
            continue  # exact registered source archived once below
        target = evidence/rel
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, target)
        if bound(target) != full_inventory[str(p.relative_to(ROOT))]:
            raise AssertionError('Compact copy differs: '+str(p))
        selected.append(target)

    archive = output/'exact_sources.tar.gz'
    source_members = {}
    with tarfile.open(archive, 'x:gz', compresslevel=6) as tar:
        for name, expected in sorted(protocol['source_sha256'].items()):
            source = protocol_path.parent/'source'/name
            if not source.is_file() or sha(source) != expected:
                raise AssertionError('Frozen executed source differs: '+name)
            member = 'registered_executed_source/'+name
            tar.add(source, arcname=member, recursive=False)
            source_members[member] = bound(source)
        # Small bound input metadata supplies exact settings/criteria without
        # pretending this source archive includes large raw baseline rollouts.
        for name, expected in sorted(protocol['input_sha256'].items()):
            source = ROOT/name
            if source.suffix.lower() not in {'.json','.md','.txt'} or source.stat().st_size > 1024*1024:
                continue
            if sha(source) != expected:
                raise AssertionError('Registered metadata input changed: '+name)
            member = 'registered_input_metadata/'+name
            tar.add(source, arcname=member, recursive=False)
            source_members[member] = bound(source)
        # Caption/runtime API adapters and the independent verifier's binding
        # helper were added after physics. Preserve their exact readable source
        # and registered runtime-source snapshots without labeling them as the
        # controller source of a physical episode.
        for source in sorted((BASE/'analysis').rglob('*.py')):
            if '__pycache__' in source.parts:
                continue
            member = 'later_analysis_source/'+str(source.relative_to(ROOT))
            tar.add(source, arcname=member, recursive=False)
            source_members[member] = bound(source)
        member = 'later_curation_source/curate.py'
        tar.add(Path(__file__), arcname=member, recursive=False)
        source_members[member] = bound(Path(__file__))
    source_count = verify_tar(archive, source_members)
    write(output/'source_manifest.json', dict(files=source_members,
        qualification='Registered executed-protocol physics/controller/analysis source and small metadata inputs are exact frozen bindings. Post-physics runtime/binding/reading source copies under later_analysis_source are separately labeled; they are not the source of physical episodes. Later curator is separately labeled. Raw campaign retains prior failed/development stages; compact source archive is not a complete environment/dense-input restoration.'))

    # Full old and new stage files are retained, including failed setup source,
    # dense NPZ/JSONL, original clips and closed reports. A raw archive outside
    # BASE avoids recursive inclusion; curation outputs themselves stay separate.
    raw_archive.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(raw_archive, 'x:gz', compresslevel=6) as tar:
        for source in original_files:
            name = str(source.relative_to(ROOT))
            if bound(source) != full_inventory[name]:
                raise AssertionError('Experiment changed during curation: '+name)
            tar.add(source, arcname=name, recursive=False)
    raw_count = verify_tar(raw_archive, full_inventory)
    manifest = {str(p.relative_to(output)):bound(p) for p in selected}
    write(output/'manifest.json', dict(files=manifest,
        local_raw_archive=dict(path=str(raw_archive.relative_to(ROOT)), **bound(raw_archive))))
    receipt = dict(iteration='I-109', compact_files=len(selected),
        compact_bytes=sum(x['bytes'] for x in manifest.values()),
        executed_protocol_sha256=sha(protocol_path), closed_scientific_episodes=list(closed),
        old_Mars_or_all79_parity_claim=False,
        exact_source_archive=dict(path='exact_sources.tar.gz', **bound(archive), regular_members=source_count,
                                  all_member_hashes_verified=True),
        full_local_archive=dict(path=str(raw_archive.relative_to(ROOT)), **bound(raw_archive),
                                regular_members=raw_count, all_member_hashes_verified=True),
        raw_existing_files_unchanged=all(bound(ROOT/name)==expected for name,expected in full_inventory.items()),
        root_readme_untouched=True,
        source_scope='Opt-in diagnostic candidate source preserved; no core/default promotion. Current-source replay would be a new experiment.')
    write(output/'curation_receipt.json', receipt)
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
