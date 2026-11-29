"""Validate closed I111 evidence and create a new, selected reading bundle.

This later documentation tool runs no simulation or metric reduction. It
refuses existing outputs; it does not modify the curated source/data tree.
"""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import re
import tarfile
import zipfile

STUDY = Path(__file__).resolve().parent
ROOT = STUDY.parents[3]
BASE = ROOT / 'results/coordinated_terrain_preview_20261129'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def bound(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return {'bytes': path.stat().st_size, 'sha256': h.hexdigest()}


def read(path):
    return json.loads(path.read_text())


def write_new(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write('\n')


def main():
    archive = ROOT / 'results/I111-coordinated-terrain-preview-review-20261129.zip'
    validation = STUDY / 'validation.json'
    receipt = STUDY / 'reading_bundle_receipt.json'
    if any(path.exists() for path in [archive, validation, receipt]):
        raise FileExistsError('Closed outputs exist; preserve them and use a new stage.')

    compact = read(STUDY / 'manifest.json')
    for relative, expected in compact['files'].items():
        assert bound(STUDY / relative) == expected, relative
    raw = compact['local_raw_archive']
    assert bound(ROOT / raw['path']) == {k: raw[k] for k in ['bytes', 'sha256']}
    source = read(STUDY / 'source_manifest.json')['files']
    with tarfile.open(STUDY / 'exact_sources.tar.gz') as tar:
        members = [member for member in tar.getmembers() if member.isfile()]
        assert len(members) == len(source)
        assert len({member.name for member in members}) == len(members)
        assert {member.name for member in members} == set(source)
        for member in members:
            data = tar.extractfile(member).read()
            assert {'bytes': len(data), 'sha256': digest(data)} == source[member.name]
    curation = read(STUDY / 'curation_receipt.json')
    assert curation['raw_existing_files_unchanged']
    assert curation['external_registered_input_files'] == 42
    for relative, expected in read(STUDY / 'curation_registration.json')['external_registered_inputs'].items():
        assert bound(ROOT / relative) == expected, relative

    media = read(BASE / 'publication/final_manifest.json')
    for relative, expected in media['files'].items():
        assert bound(BASE / relative) == expected, relative
    primary = read(BASE / 'evaluation/completed_stage01/report.json')
    comparison = read(BASE / 'verification/comparison_stage01/report.json')
    assert comparison['all_agree'] and comparison['independent_reference_integrity_all_pass']
    assert not primary['paired']['adopted']
    assert not primary['paired']['P_promising_for_further_study']
    assert all(case['performance_passed'] and
               case['raw_current_native_target_view']['performance_passed']
               for case in primary['cases'].values())

    documents = [ROOT / name for name in [
        'ITERATION_LOG.md', 'docs/CHATGPT_CONTROL_CONTEXT.md',
        'docs/TEAMMATE_HANDOFF.md', 'docs/iterations/2026-11-29/README.md',
        'docs/iterations/2026-11-29/REPRODUCE.md']]
    checked_links = []
    for relative in re.findall(r'\]\(([^)]+)\)', (STUDY / 'README.md').read_text()):
        if relative.startswith(('http:', 'https:', '#')):
            continue
        path = STUDY / relative.split('#')[0]
        assert path.exists() or path.resolve() == validation, relative
        checked_links.append(relative)
    context = documents[1].read_text()
    assert 'Revision 42' in context and '## 53. I-111:' in context
    result = {
        'iteration': 'I-111', 'utc': datetime.now(timezone.utc).isoformat(),
        'scope': 'Documentation/evidence preservation only; no physical replay or new scoring.',
        'compact_file_hashes_checked': len(compact['files']),
        'source_archive_members_checked': len(source),
        'raw_archive_hash_checked': True,
        'raw_members_verified_by_curator': curation['full_local_archive']['regular_members'],
        'external_input_hashes_checked': 42,
        'final_manifest_bindings_checked': len(media['files']),
        'study_readme_links_checked': checked_links,
        'original_absolute_checks_both_views_pass_all_three': True,
        'preview_improvement_rejected': True,
        'independent_metric_comparisons_agree': comparison['comparisons'],
        'root_document_bindings': {str(path.relative_to(ROOT)): bound(path) for path in documents},
        'default_changes': False, 'passed': True}
    write_new(validation, result)
    assert all((STUDY / relative.split('#')[0]).exists() for relative in checked_links)

    files = {str(path.relative_to(ROOT)): path for path in STUDY.rglob('*')
             if path.is_file() and '__pycache__' not in path.parts}
    files.update({str(path.relative_to(ROOT)): path for path in documents})
    guide = ROOT / 'docs/iterations/2026-11-26/presentation-preparation/control-and-observer-study-guide.pdf'
    files[str(guide.relative_to(ROOT))] = guide
    for relative in media['files']:
        if relative.endswith('.mp4'):
            path = BASE / relative
            files[str(path.relative_to(ROOT))] = path
    start = (
        '# I-111 reading bundle — 29 November 2026\n\n'
        'Start with docs/iterations/2026-11-29/coordinated-terrain-preview/README.md.\n'
        'The full and entry comparison MP4s are under results/coordinated_terrain_preview_20261129/publication/.\n'
        'The four-page findings PDF is inside the study evidence/analysis/findings_stage01/.\n'
        'For controller equations, read the older control-and-observer-study-guide.pdf, then the latest context revision42.\n\n'
        'Native remains selected. All three completed/pass absolute checks, but both candidate methods regress.\n'
        'This selected reading bundle includes compact evidence, source archives and videos; dense raw recordings and the simulator environment are separate.\n'
        'Restore source archives at their original repository paths only in a separate checkout.\n').encode()
    member_bindings = {name: bound(path) for name, path in files.items()}
    member_bindings['START_HERE.md'] = {'bytes': len(start), 'sha256': digest(start)}
    with zipfile.ZipFile(archive, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as package:
        for name, path in sorted(files.items()):
            package.write(path, name)
        package.writestr('START_HERE.md', start)
        package.writestr('MEMBER_MANIFEST.json', json.dumps(member_bindings, indent=2, sort_keys=True)+'\n')
    with zipfile.ZipFile(archive) as package:
        assert len(package.namelist()) == len(set(package.namelist()))
        assert set(package.namelist()) == set(member_bindings) | {'MEMBER_MANIFEST.json'}
        for name, expected in member_bindings.items():
            data = package.read(name)
            assert {'bytes': len(data), 'sha256': digest(data)} == expected, name
    write_new(receipt, {
        'iteration': 'I-111', 'archive': str(archive.relative_to(ROOT)),
        **bound(archive), 'members': len(member_bindings)+1,
        'all_member_hashes_verified': True,
        'source': {'path': str(Path(__file__).relative_to(ROOT)), **bound(Path(__file__))},
        'scope': 'New selected reading archive; older bundles unchanged. Dense raw/environment separate.'})
    print(json.dumps(read(receipt), indent=2))


if __name__ == '__main__':
    main()
