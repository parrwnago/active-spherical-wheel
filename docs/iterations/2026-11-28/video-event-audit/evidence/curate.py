"""Preserve the closed I-92 analyses, compact evidence and full local bundle."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import shutil
import tarfile

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
DOC = ROOT / 'docs/iterations/2026-11-28/video-event-audit'


def binding(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1048576), b''):
            h.update(chunk)
    return {'bytes': p.stat().st_size, 'sha256': h.hexdigest()}


def write(p, value):
    with p.open('x') as f:
        json.dump(value, f, indent=2, allow_nan=False)
        f.write('\n')


def main():
    files = sorted(p for p in HERE.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    members = {str(p.relative_to(HERE)): binding(p) for p in files}
    archive = ROOT / 'results/I92-video-event-audit-20261128-stage01.tar.gz'
    assert not archive.exists()
    write(DOC / 'curation_registration.json', {
        'iteration': 'I-92', 'utc': datetime.now(timezone.utc).isoformat(),
        'source': {str(Path(__file__).relative_to(ROOT)): binding(Path(__file__))},
        'local_root': str(HERE.relative_to(ROOT)), 'files_before_curation': members,
        'scope': 'Copy reports/reduced arrays/exact diagnostics; preserve generated model/frozen source in full local bundle. No physical outcome processing.'})
    with tarfile.open(archive, 'w:gz') as tar:
        for p in files:
            tar.add(p, arcname=str(p.relative_to(HERE)), recursive=False)
    with tarfile.open(archive, 'r:gz') as tar:
        regular = [m for m in tar.getmembers() if m.isfile()]
        assert len(regular) == len(members)
        for member in regular:
            stream = tar.extractfile(member)
            h = hashlib.sha256()
            for chunk in iter(lambda: stream.read(1048576), b''):
                h.update(chunk)
            assert {'bytes': member.size, 'sha256': h.hexdigest()} == members[member.name]
    evidence = DOC / 'evidence'
    evidence.mkdir(exist_ok=False)
    copied = {}
    for p in files:
        relative = p.relative_to(HERE)
        if any(part in ['known_model', 'registered_source'] for part in relative.parts):
            continue
        if relative.parts[0].startswith('summary_stage') and p.name.startswith('page_'):
            continue
        if p.suffix not in ['.py', '.json', '.md', '.csv', '.npz', '.png', '.pdf']:
            continue
        target = evidence / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, target)
        assert binding(target) == members[str(relative)]
        copied[str(target.relative_to(DOC))] = binding(target)
    write(DOC / 'manifest.json', {'iteration': 'I-92', 'relative_base': '.', 'files': copied})
    write(DOC / 'curation_receipt.json', {
        'iteration': 'I-92', 'client_date': '2026-11-28',
        'archive': {'path': str(archive.relative_to(ROOT)), **binding(archive),
                    'regular_members': len(members), 'all_member_sizes_and_hashes_verified': True},
        'compact_files': len(copied), 'compact_bytes': sum(x['bytes'] for x in copied.values()),
        'full_member_inventory': 'curation_registration.json',
        'parent_physics': 'results/baseline_trajectory_suite_20261128/curation/raw_evidence_stage01/i91_full_evidence.tar.gz',
        'parent_seal_sha256': binding(ROOT / 'results/baseline_trajectory_suite_20261128/campaign/outputs_sealed.json')['sha256'],
        'preservation': 'Original audit stages unchanged, original I-91 recordings/archive required for reproducing source paths. Local bundle includes generated diagnostic known model and frozen source; encoded I-91 videos remain in original campaign.'})
    print(json.dumps({'regular_members': len(members), 'compact_files': len(copied), 'archive': str(archive), **binding(archive)}))


if __name__ == '__main__':
    main()
