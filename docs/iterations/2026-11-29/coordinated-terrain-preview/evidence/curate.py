"""Preserve closed I111 evidence without changing prior trials or root README.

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
        if len(members) != len(files) or {m.name for m in members} != set(files):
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


def read_report(path, iteration=True):
    path = Path(path).resolve()
    if not path.is_file():
        raise ValueError('Missing closed report: '+str(path))
    value = json.loads(path.read_text())
    if iteration and value.get('iteration') != 'I-111':
        raise ValueError('Wrong report iteration: '+str(path))
    return value


def episode_receipt(directory, name, condition):
    path = directory/name
    value = read_report(path, iteration=False)
    if not condition(value):
        raise ValueError('Unclosed or inconsistent episode receipt: '+str(path))
    return dict(path=str(path.relative_to(ROOT)), **bound(path), contents=value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--episode', type=Path, action='append', required=True,
                        help='One closed final scientific episode path; provide all three declared jobs')
    parser.add_argument('--primary', type=Path, required=True)
    parser.add_argument('--independent', type=Path, required=True)
    parser.add_argument('--comparison', type=Path, required=True)
    parser.add_argument('--media', type=Path, required=True)
    parser.add_argument('--media-qa', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=ROOT/'docs/iterations/2026-11-29/coordinated-terrain-preview')
    parser.add_argument('--raw-archive', type=Path, default=ROOT/'results/I111-coordinated-terrain-preview-full-evidence-20261129.tar.gz')
    args = parser.parse_args()
    output = args.output.resolve()
    raw_archive = args.raw_archive.resolve()
    protocol_path = args.protocol.resolve()
    protocol = json.loads(protocol_path.read_text())
    if protocol.get('iteration') != 'I-111':
        raise ValueError('I111 frozen executed protocol required')
    declared={job['job_id']:job for job in protocol['runner_settings']['jobs']}
    closed={}
    for supplied in args.episode:
        directory=supplied.resolve()
        if not directory.is_relative_to(BASE):
            raise ValueError('Final I111 episodes must be inside this experiment tree')
        outcome=read_report(directory/'outcome.json')
        job_id=outcome.get('job_id')
        if job_id not in declared or job_id in closed:
            raise ValueError('Exactly one closed outcome for each declared I111 job required')
        job=declared[job_id]
        if not (outcome.get('iteration')=='I-111' and outcome.get('job')==job
                and outcome.get('variant')==job['variant']
                and outcome.get('recording_saved') and outcome.get('integrity_passed')
                and outcome.get('source_inputs_unchanged')
                and outcome.get('completion_is_not_acceptance')
                and outcome.get('no_default_change')
                and outcome.get('protocol_sha256')==sha(protocol_path)):
            raise ValueError('Closed correctly bound scientific outcome required: '+str(directory))
        proofs={}
        if job['variant']=='N':
            if not (outcome.get('native_output_policy_unchanged')
                    and outcome.get('native_I109_all50_exact')
                    and outcome.get('physical_horizon_reached')
                    and abs(float(outcome.get('actual_end_s',-1.))-job['physical_stop_s'])<=1e-8
                    and outcome.get('precision_rows')==protocol['runner_settings']['expected_rows']):
                raise ValueError('Native requires unchanged policy, full horizon and exact I109 all50 parity')
            proofs['native_I109_all50']=episode_receipt(directory,'native_I109_all50_receipt.json',
                lambda r:r.get('passed') and r.get('field_count')==50
                and len(r.get('fields',{}))==50 and all(r['fields'].values())
                and r.get('shortened_terminal_exception') is False)
        if job['variant'] in ('C','P') and not outcome.get('initial_pair_exact'):
            raise ValueError('Same-fixture initial pair equality is required')
        if job['variant'] in ('C','P'):
            proofs['initial_pair']=episode_receipt(directory,'initial_pair_receipt.json',
                lambda r:r.get('passed') and bool(r.get('initial_exact')) and all(r['initial_exact'].values()))
        if job['variant']=='P':
            if not outcome.get('current_preview_prefix_exact'):
                raise ValueError('P requires its closed C/P precontrast equality receipt')
            proofs['current_preview_prefix']=episode_receipt(directory,'current_preview_prefix_receipt.json',
                lambda r:r.get('passed') and r.get('field_count')==49
                and len(r.get('exact_fields',{}))==49 and all(r['exact_fields'].values()))
        closed[job_id]=dict(path=str(directory.relative_to(ROOT)),outcome=outcome,proofs=proofs)
    if set(closed)!=set(declared) or len(closed)!=3:
        raise ValueError('All three declared new simple-terrain episodes must be closed')
    closures = {name: path.resolve() for name, path in [('primary', args.primary),
                ('independent', args.independent), ('comparison', args.comparison),
                ('media', args.media), ('media_qa', args.media_qa)]}
    reports={name:read_report(path,iteration=name in ('primary','independent','comparison','media'))
             for name,path in closures.items()}
    for name in ('primary','independent'):
        if set(reports[name].get('cases',{})) != set(declared):
            raise ValueError('All three cases required in closed '+name+' report')
    if not reports['comparison'].get('all_agree'):
        raise ValueError('Final primary/independent report comparison must be closed and agree')
    if reports['media_qa'].get('result') != 'PASS' and reports['media_qa'].get('passed') is not True:
        raise ValueError('Closed successful media QA required')
    if not (reports['media'].get('closed') and set(reports['media'].get('cases',[]))==set(declared)):
        raise ValueError('Closed I111 final media manifest covering all three cases required')
    media_files=reports['media'].get('files',{})
    if sum(Path(name).suffix.lower()=='.mp4' for name in media_files)<2:
        raise ValueError('Both fixed full/focus media products must be bound in final manifest')
    for name,expected in media_files.items():
        candidates={p.resolve() for p in [BASE/name,closures['media'].parent/name]}
        matches=[p for p in candidates if p.is_relative_to(BASE) and p.is_file() and bound(p)==expected]
        if len(matches)!=1:
            raise ValueError('Final media manifest member changed: '+name)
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
    # Include the exact declared external inputs (native baseline arrays, gain
    # cache, mesh validations and simulator plugins), without copying entire old
    # campaigns or changing their existing archives. Source is already frozen
    # inside the protocol tree. These are distinct from new outcome arrays.
    external_inputs={}
    for name,expected in protocol['input_sha256'].items():
        path=ROOT/name
        if not path.is_file() or sha(path)!=expected:
            raise ValueError('Executed-protocol input changed: '+name)
        if not path.resolve().is_relative_to(BASE):
            external_inputs[name]=bound(path)
    raw_inventory={**full_inventory,**external_inputs}
    output.mkdir(parents=True, exist_ok=True)  # a root-authored README may already exist
    write(output/'curation_registration.json', dict(iteration='I-111',
        utc=datetime.now(timezone.utc).isoformat(), curator=bound(Path(__file__)),
        executed_protocol=dict(path=str(protocol_path.relative_to(ROOT)), **bound(protocol_path)),
        closure_reports={k:dict(path=str(p.relative_to(ROOT)), **bound(p)) for k,p in closures.items()},
        closed_scientific_episodes=closed,
        old_Mars_or_all79_parity_claim=False,
        raw_existing_files=full_inventory,
        external_registered_inputs=external_inputs,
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
        # New diagnostic/publication/development source outside the executed
        # protocol is archived with an explicit separate label. Earlier tested
        # stages are preserved; a later file never replaces their frozen copy.
        registered = set(protocol['source_sha256'])
        for source in sorted(BASE.rglob('*.py')):
            if '__pycache__' in source.parts or source == Path(__file__):
                continue
            name = str(source.relative_to(ROOT))
            if name in registered or 'protocol' in source.relative_to(BASE).parts or 'campaign' in source.relative_to(BASE).parts:
                continue
            member = 'development_or_later_source/'+name
            tar.add(source, arcname=member, recursive=False)
            source_members[member] = bound(source)
        member = 'later_curation_source/curate.py'
        tar.add(Path(__file__), arcname=member, recursive=False)
        source_members[member] = bound(Path(__file__))
    source_count = verify_tar(archive, source_members)
    write(output/'source_manifest.json', dict(files=source_members,
        qualification='Registered executed-protocol physics/controller/analysis source and small metadata inputs are exact frozen bindings. Development or later source copies are separately labeled; they are not substituted for the executed frozen protocol source. Later curator is separately labeled. Raw campaign retains prior failed/development stages; compact source archive is not a complete environment/dense-input restoration.'))

    # Full old and new stage files are retained, including failed setup source,
    # dense NPZ/JSONL, original clips and closed reports. A raw archive outside
    # BASE avoids recursive inclusion; curation outputs themselves stay separate.
    raw_archive.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(raw_archive, 'x:gz', compresslevel=6) as tar:
        for name,expected in sorted(raw_inventory.items()):
            source=ROOT/name
            if bound(source) != expected:
                raise AssertionError('Experiment changed during curation: '+name)
            tar.add(source, arcname=name, recursive=False)
    raw_count = verify_tar(raw_archive, raw_inventory)
    manifest = {str(p.relative_to(output)):bound(p) for p in selected}
    write(output/'manifest.json', dict(files=manifest,
        local_raw_archive=dict(path=str(raw_archive.relative_to(ROOT)), **bound(raw_archive))))
    final_paths={str(p.relative_to(ROOT)) for p in regular_files(BASE)
                 if 'curation' not in p.relative_to(BASE).parts}
    unchanged=(final_paths==set(full_inventory)
               and all(bound(ROOT/name)==expected for name,expected in raw_inventory.items()))
    if not unchanged:
        raise AssertionError('Original experiment or declared external input changed during curation')
    receipt = dict(iteration='I-111', compact_files=len(selected),
        compact_bytes=sum(x['bytes'] for x in manifest.values()),
        executed_protocol_sha256=sha(protocol_path), closed_scientific_episodes=list(closed),
        old_Mars_or_all79_parity_claim=False,
        exact_source_archive=dict(path='exact_sources.tar.gz', **bound(archive), regular_members=source_count,
                                  all_member_hashes_verified=True),
        full_local_archive=dict(path=str(raw_archive.relative_to(ROOT)), **bound(raw_archive),
                                regular_members=raw_count, all_member_hashes_verified=True),
        external_registered_input_files=len(external_inputs),
        external_registered_input_bytes=sum(x['bytes'] for x in external_inputs.values()),
        raw_existing_files_unchanged=unchanged,
        completion_and_acceptance={job:dict(physical_horizon_reached=row['outcome']['physical_horizon_reached'],
            physical_failure=row['outcome']['physical_failure'],
            application_passed=reports['primary']['cases'][job]['performance_passed']) for job,row in closed.items()},
        paired_decision=reports['primary']['paired'],
        raw_scope='All existing new-study files plus exact external executed-protocol input subset. Prior full campaign archives are not duplicated or modified.',
        root_readme_untouched=True,
        source_scope='Opt-in diagnostic candidate source preserved; no core/default promotion. Current-source replay would be a new experiment.')
    write(output/'curation_receipt.json', receipt)
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
