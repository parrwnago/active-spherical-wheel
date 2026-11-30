"""Lightweight I115 posthoc-view preservation; never launches physics or encoding.

Run compact only after closed overlay audit/media QA and root GO. Run zip only
after the root study README is final and a separate delivery GO is supplied.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import json
import shutil
import tarfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'results/mars_contact_companion_20261130'
HERE = Path(__file__).resolve().parent
DOCS = ROOT / 'docs/iterations/2026-11-30/mars-contact-companion'
TEXT = {'.py', '.json', '.xml', '.md', '.txt', '.log', '.diff', '.yaml', '.sh'}
STILLS = {'.png', '.jpg', '.jpeg'}


def bind(path):
    path = Path(path)
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return dict(bytes=path.stat().st_size, sha256=h.hexdigest())


def load(path):
    return json.loads(Path(path).read_text())


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def files(directory):
    return [path for path in sorted(Path(directory).rglob('*')) if path.is_file()
            and '__pycache__' not in path.parts and path.suffix != '.pyc']


def rel(path):
    return str(Path(path).absolute().relative_to(ROOT))


def check(items):
    for name, expected in items.items():
        if bind(ROOT / name) != expected:
            raise AssertionError('Bound input changed: ' + name)


def resolve(name, owner, expected):
    if isinstance(expected, dict) and 'path' in expected:
        declared = Path(expected['path'])
        declared = (declared if declared.is_absolute() else ROOT / declared).resolve()
        if not declared.is_relative_to(ROOT):
            raise ValueError('Declared binding path is outside ROOT: ' + str(expected['path']))
        candidates = {declared}
    else:
        candidates = {path.resolve() for path in [ROOT / name, BASE / name, Path(owner).parent / name]}
    expected_digest = expected if isinstance(expected, str) else expected['sha256']
    expected_bytes = None if isinstance(expected, str) else expected['bytes']
    result = [path for path in candidates if path.is_relative_to(ROOT) and path.is_file()
              and bind(path)['sha256'] == expected_digest
              and (expected_bytes is None or path.stat().st_size == expected_bytes)]
    if len(result) != 1:
        raise ValueError('No unique unchanged declared file: ' + name)
    return result[0]


def go(path):
    value = load(path)
    if value.get('iteration') != 'I-115' or not str(value.get('decision', '')).startswith('GO'):
        raise ValueError('Explicit I115 root GO required')


def passed(path):
    value = load(path)
    if value.get('passed') is not True and value.get('result') != 'PASS':
        raise ValueError('Closed successful audit/QA required: ' + str(path))
    return value


def registered_inputs(registrations):
    result = {}
    for path in registrations:
        value = load(path)
        for key in ['sources', 'inputs', 'source_sha256', 'input_sha256', 'source_inputs', 'inputs_and_source', 'reused_inputs']:
            table = value.get(key, {})
            if isinstance(table, dict):
                entries = table.items()
            elif isinstance(table, list):
                if any(not isinstance(item, dict) or not isinstance(item.get('path'), str)
                       or 'bytes' not in item or 'sha256' not in item for item in table):
                    raise ValueError('Malformed declared binding list in ' + str(path) + ': ' + key)
                entries = [(item['path'], item) for item in table]
            else:
                raise ValueError('Expected binding dictionary/list in ' + str(path) + ': ' + key)
            for name, expected in entries:
                if not isinstance(expected, str) and not (isinstance(expected, dict) and 'sha256' in expected):
                    continue
                source = resolve(name, path, expected)
                result[rel(source)] = bind(source)
    return result


def compact(args):
    go(args.root_go)
    passed(args.field_audit)
    passed(args.qa)
    declaration = load(args.manifest)
    resolved = {name: resolve(name, args.manifest, value) for name, value in declaration['files'].items()}
    movies = [path for path in resolved.values() if path.suffix.lower() == '.mp4']
    if not movies or any(not path.is_relative_to(BASE) for path in movies):
        raise ValueError('New companion MP4 payload must be inside new I115 BASE')
    registrations = [path.resolve() for path in args.registration]
    reused = registered_inputs(registrations)
    for path in args.reuse_input:
        reused[rel(path.resolve())] = bind(path)
    if not reused:
        raise ValueError('Exact reused I114 data/model/video input bindings are required')
    protected = {rel(path): bind(path) for path in args.protect}
    evidence = {path.resolve() for path in files(BASE) if path.suffix.lower() in TEXT}
    evidence.update(path.resolve() for path in files(HERE) if path.suffix.lower() in TEXT)
    manifest_stills = {path for path in resolved.values() if path.suffix.lower() in STILLS}
    chosen_stills = {path.resolve() for path in args.still} if args.still else manifest_stills
    if not chosen_stills.issubset(manifest_stills):
        raise ValueError('Selected encoded still must be bound by the final manifest')
    evidence.update(chosen_stills)
    evidence.update(path for path in resolved.values() if path.suffix.lower() == '.pdf')
    evidence.update(path.resolve() for path in [args.manifest, args.field_audit, args.qa, args.root_go, *registrations, *args.evidence])
    sources = {path.resolve() for path in files(BASE) + files(HERE)
               if path.suffix.lower() in {'.py', '.xml', '.yaml'} or path.name == 'config.json'}
    sources.update(path.resolve() for path in args.source)
    selected = {rel(path): bind(path) for path in evidence | sources}
    out = args.docs.resolve()
    targets = [out / name for name in ['evidence', 'manifest.json', 'source_manifest.json', 'exact_new_sources.tar.gz', 'preservation_receipt.json', 'preservation_registration.json']]
    if out.is_relative_to(BASE) or any(path.exists() for path in targets):
        raise FileExistsError('Preservation outputs must be fresh and outside new BASE')
    save(out / 'preservation_registration.json', dict(iteration='I-115', utc=datetime.now(timezone.utc).isoformat(),
         executed_source=dict(path=rel(Path(__file__)), **bind(Path(__file__))), selected_new_evidence=selected,
         reused_inputs=reused, protected_older_files=protected,
         scope='Pure posthoc display of the saved I114 run. No new physics, controller changes, old archive edits or physical protocol refreeze. Registration preserves this later read/copy, not physical preregistration.'))
    for name, value in selected.items():
        path = ROOT / name
        destination = out / 'evidence' / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, destination)
        if bind(destination) != value:
            raise AssertionError('Copied new evidence differs: ' + name)
    archive = out / 'exact_new_sources.tar.gz'
    source_inventory = {rel(path): bind(path) for path in sources}
    with tarfile.open(archive, 'x:gz', compresslevel=6) as stream:
        for name in source_inventory:
            stream.add(ROOT / name, arcname=name, recursive=False)
    with tarfile.open(archive, 'r:gz') as stream:
        members = stream.getmembers()
        if len(members) != len(source_inventory) or {item.name for item in members} != set(source_inventory):
            raise AssertionError('New-source archive inventory differs')
        for item in members:
            data = stream.extractfile(item).read()
            if len(data) != source_inventory[item.name]['bytes'] or hashlib.sha256(data).hexdigest() != source_inventory[item.name]['sha256']:
                raise AssertionError('New-source archive member differs: ' + item.name)
    check(selected)
    check(reused)
    check(protected)
    save(out / 'source_manifest.json', dict(files=source_inventory,
         scope='Exact new posthoc-view/audit/render/config/helper source; earlier I114 physical source and raw data remain separately identified, not recopied or refrozen. Retained tested/failed source versions keep their original paths.'))
    save(out / 'manifest.json', dict(files={str(path.relative_to(out)): bind(path) for path in files(out / 'evidence')}))
    value = dict(iteration='I-115', compact_files=len(selected), compact_bytes=sum(item['bytes'] for item in selected.values()),
         new_source_archive=dict(path='exact_new_sources.tar.gz', **bind(archive), members=len(source_inventory), all_member_hashes_verified=True),
         publication_manifest=dict(path=rel(args.manifest), **bind(args.manifest)),
         field_audit=dict(path=rel(args.field_audit), **bind(args.field_audit)), qa=dict(path=rel(args.qa), **bind(args.qa)),
         video_files={rel(path): bind(path) for path in movies}, reused_input_count=len(reused), protected_older_file_count=len(protected),
         selected_image_files={rel(path): bind(path) for path in evidence if path.suffix.lower() in STILLS},
         omitted_duplicate_or_unselected_manifest_stills=len(manifest_stills - evidence),
         all_manifest_members_verified_before_still_selection=True,
         all_selected_bytes_unchanged=True, no_new_physics=True, no_physical_protocol_refreeze=True)
    save(out / 'preservation_receipt.json', value)
    print(json.dumps(value, indent=2))


def bundle(args):
    go(args.root_go)
    docs, out = args.docs.resolve(), args.output.resolve()
    archive, receipt = out.with_suffix('.zip'), out.with_suffix('.receipt.json')
    if out.is_relative_to(BASE) or any(path.exists() for path in [out, archive, receipt]):
        raise FileExistsError('Use a fresh companion delivery outside BASE')
    preservation = load(docs / 'preservation_receipt.json')
    registration = load(docs / 'preservation_registration.json')
    if preservation.get('iteration') != 'I-115' or not preservation.get('all_selected_bytes_unchanged'):
        raise ValueError('Closed I115 preservation required')
    if not (docs / 'README.md').is_file():
        raise ValueError('Final root-authored study README is required')
    check(preservation['video_files'])
    for name, expected in load(docs / 'manifest.json')['files'].items():
        if bind(docs / name) != expected:
            raise AssertionError('Compact evidence changed after preservation: ' + name)
    source_archive = preservation['new_source_archive']
    if bind(docs / source_archive['path']) != {key: source_archive[key] for key in ['bytes', 'sha256']}:
        raise AssertionError('Exact new-source archive changed after preservation')
    for key in ['selected_new_evidence', 'reused_inputs', 'protected_older_files']:
        check(registration[key])
    chosen = {'review/' + str(path.relative_to(docs)): path for path in files(docs)}
    for name in preservation['video_files']:
        path = ROOT / name
        chosen['videos/' + path.name] = path
    for source in args.extra_payload:
        path = source.resolve()
        if not path.is_file() or not path.is_relative_to(BASE):
            raise ValueError('Explicit derived ZIP-only payload must be inside new I115 BASE')
        target = 'data/' + path.name
        if target in chosen:
            raise ValueError('Duplicate ZIP-only payload filename: ' + target)
        chosen[target] = path
    for source in args.extra_note:
        path = source.resolve()
        if not path.is_file() or not path.is_relative_to(ROOT):
            raise ValueError('Extra note must be an existing repository file')
        target = 'notes/' + rel(path)
        if target in chosen:
            raise ValueError('Duplicate extra note filename: ' + target)
        chosen[target] = path
    before = {name: bind(path) for name, path in chosen.items()}
    out.mkdir(parents=True, exist_ok=False)
    save(out / 'delivery_registration.json', dict(iteration='I-115', utc=datetime.now(timezone.utc).isoformat(),
         source=dict(path=rel(Path(__file__)), **bind(Path(__file__))), selected_files={name: dict(source=rel(chosen[name]), **value) for name, value in before.items()},
         scope='Later display-only package after root final README/GO. Old I114 raw data remains at its separately recorded paths.'))
    for name, path in chosen.items():
        destination = out / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, destination)
        if bind(destination) != before[name]:
            raise AssertionError('Portable copy differs: ' + name)
    (out / 'README.md').write_text('''# I115 saved-run contact companion

See videos/ and review/README.md. This adds an underside contact display to the saved I114 Mars run; no new physics or controller change occurred.

The field/frame audit distinguishes logged simulator truth, observer-equivalent information and reconstructed overlays. The native geometric-preview overlay is an offline mapped candidate, not a logged future contact or a terrain/dynamics forecast: native virtual supports at the selected horizon (at most120ms) are mapped through the future-to-current PATCH POSE. Solid gold marks geometrically exposed mapped candidates. Dashed gold marks a positive recorded preparation weight whose mapped candidate is not geometrically exposed; these are different conditions and neither is a future-contact probability. Read the audit, derived semantic JSON and render-selection qualification before interpreting a marker as physical contact.

review/ contains compact audits, selected stills, exact new source/checksums and provenance; videos/ contains every final companion product. The original I114 raw arrays/models/videos and physical source archive remain at the paths and hashes in review/preservation_registration.json. This is a posthoc visualization package, not a new physical experiment or a complete simulation environment.

When supplied, data/ contains explicitly selected already-derived display payloads so the overlay samples can be inspected without loading the old large precision NPZ. These files are ZIP-only, outside Git compact evidence. Rebuilding the complete display still requires the separately identified original models/videos. notes/ contains optional current iteration and dated notes.
''')
    payload = {str(path.relative_to(out)): bind(path) for path in files(out)}
    save(out / 'MANIFEST.json', dict(files=payload, scope='Manifest excludes itself and subsequently written SHA256SUMS.'))
    (out / 'SHA256SUMS').write_text(''.join(value['sha256'] + '  ' + name + '\n' for name, value in payload.items()))
    all_files = {str(path.relative_to(out)): bind(path) for path in files(out)}
    with zipfile.ZipFile(archive, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as stream:
        for name in all_files:
            stream.write(out / name, arcname=name)
    with zipfile.ZipFile(archive) as stream:
        if len(stream.infolist()) != len(all_files) or set(stream.namelist()) != set(all_files):
            raise AssertionError('ZIP member inventory differs')
        for name, value in all_files.items():
            data = stream.read(name)
            if len(data) != value['bytes'] or hashlib.sha256(data).hexdigest() != value['sha256']:
                raise AssertionError('ZIP member differs: ' + name)
    for name, path in chosen.items():
        if bind(path) != before[name]:
            raise AssertionError('Selected source changed during delivery: ' + name)
    for key in ['selected_new_evidence', 'reused_inputs', 'protected_older_files']:
        check(registration[key])
    value = dict(iteration='I-115', zip=dict(path=rel(archive), **bind(archive)), members=len(all_files),
         all_member_hashes_verified=True, selected_and_reused_bytes_unchanged=True, no_new_physics=True,
         zip_only_derived_payloads={str(path.relative_to(out)): bind(path) for path in files(out / 'data')},
         extra_notes={str(path.relative_to(out)): bind(path) for path in files(out / 'notes')})
    save(receipt, value)
    print(json.dumps(value, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='mode', required=True)
    compact_parser = subparsers.add_parser('compact')
    compact_parser.add_argument('--manifest', type=Path, required=True)
    compact_parser.add_argument('--field-audit', type=Path, required=True)
    compact_parser.add_argument('--qa', type=Path, required=True)
    compact_parser.add_argument('--root-go', type=Path, required=True)
    compact_parser.add_argument('--registration', type=Path, action='append', default=[])
    compact_parser.add_argument('--reuse-input', type=Path, action='append', default=[])
    compact_parser.add_argument('--protect', type=Path, action='append', default=[])
    compact_parser.add_argument('--evidence', type=Path, action='append', default=[])
    compact_parser.add_argument('--still', type=Path, action='append', default=[],
                                help='Repeat to preserve only this reviewed subset of final-manifest stills')
    compact_parser.add_argument('--source', type=Path, action='append', default=[])
    compact_parser.add_argument('--docs', type=Path, default=DOCS)
    zip_parser = subparsers.add_parser('zip')
    zip_parser.add_argument('--root-go', type=Path, required=True)
    zip_parser.add_argument('--docs', type=Path, default=DOCS)
    zip_parser.add_argument('--extra-payload', type=Path, action='append', default=[])
    zip_parser.add_argument('--extra-note', type=Path, action='append', default=[])
    zip_parser.add_argument('--output', type=Path, default=ROOT / 'results/I115-Mars-contact-companion-presentation-20261130')
    args = parser.parse_args()
    compact(args) if args.mode == 'compact' else bundle(args)


if __name__ == '__main__':
    main()
