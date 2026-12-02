#!/usr/bin/env python3
"""Archive compact I-117 evidence; keep rollout/workspace bytes at bound paths."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for part in iter(lambda: f.read(1024 * 1024), b''):
            h.update(part)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, required=True)
    ap.add_argument('--campaign', type=Path, action='append', required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    root = args.root.resolve()
    files = {}
    raw = []

    def add(path, archive_path):
        path = path.resolve()
        assert path.is_file(), path
        assert archive_path not in files, archive_path
        files[archive_path] = path

    for path in args.campaign:
        campaign = path.resolve()
        prefix = campaign.name
        protocol = json.loads((campaign / 'protocol.json').read_text())
        # Include exact frozen sources, not a later copy of the working tree.
        for source in sorted((campaign / 'source').rglob('*')):
            if source.is_file():
                add(source, prefix + '/source/' + str(source.relative_to(campaign / 'source')))
        for source in sorted(campaign.iterdir()):
            if source.is_file():
                add(source, prefix + '/' + source.name)
        for batch in sorted(campaign.glob('batch_*')):
            assert (batch / 'closed.json').exists(), f'Batch still open: {batch}'
            for source in sorted(batch.iterdir()):
                if source.is_file():
                    add(source, prefix + '/' + batch.name + '/' + source.name)
        for case in sorted((campaign / 'cases').iterdir()):
            if not case.is_dir():
                continue
            for source in sorted(case.iterdir()):
                if source.is_file() and source.suffix in {'.json', '.log', '.txt'}:
                    add(source, prefix + '/cases/' + case.name + '/' + source.name)
                elif source.is_file() and source.suffix == '.npz':
                    raw.append(dict(path=str(source.relative_to(root)),
                                    bytes=source.stat().st_size, sha256=digest(source)))
        for index, row in enumerate(protocol['inputs']):
            source = root / row['path']
            assert digest(source) == row['sha256'], source
            add(source, prefix + '/bound_inputs/' + str(index) + '_' + source.name)
        for row in protocol['plugin_bindings']:
            source = root / row['path']
            assert digest(source) == row['sha256'], source
            add(source, prefix + '/bound_plugins/' + source.name)

    add(Path(__file__), 'archive_builder/preserve_campaigns.py')
    manifest = dict(
        iteration='I-117',
        scope='Exact frozen sources, protocol, declared cases, compact outcomes and process receipts; raw rollouts indexed below remain local. Generated per-case workspaces omitted.',
        campaigns=[str(p.resolve().relative_to(root)) for p in args.campaign],
        files=[dict(archive_path=name, source_path=str(path.relative_to(root)),
                    bytes=path.stat().st_size, sha256=digest(path))
               for name, path in sorted(files.items())],
        local_raw_recordings=raw,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for name, path in sorted(files.items()):
            archive.write(path, name)
        archive.writestr('manifest.json', json.dumps(manifest, indent=2) + '\n')
    with zipfile.ZipFile(args.output) as archive:
        assert archive.testzip() is None
        for row in manifest['files']:
            value = archive.read(row['archive_path'])
            assert len(value) == row['bytes']
            assert hashlib.sha256(value).hexdigest() == row['sha256']
    verification = dict(archive=str(args.output.resolve().relative_to(root)),
                        sha256=digest(args.output), bytes=args.output.stat().st_size,
                        verified_member_count=len(files) + 1,
                        local_raw_recording_count=len(raw),
                        local_raw_recording_bytes=sum(r['bytes'] for r in raw),
                        crc_and_all_payload_hashes='pass')
    args.output.with_suffix('.verification.json').write_text(json.dumps(verification, indent=2) + '\n')
    print(json.dumps(verification, indent=2))


if __name__ == '__main__':
    main()
