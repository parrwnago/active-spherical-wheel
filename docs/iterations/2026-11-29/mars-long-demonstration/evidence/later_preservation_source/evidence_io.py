"""Small I114 preservation helpers; these never advance a simulator."""
from pathlib import Path
import hashlib
import json
import os
import tarfile

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'results/mars_long_demonstration_20261129'
ITERATION = 'I-114'


def bind(path):
    path = Path(path)
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return {'bytes': path.stat().st_size, 'sha256': digest.hexdigest()}


def load(path):
    return json.loads(Path(path).read_text())


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def relative(path):
    return str(Path(os.path.abspath(path)).relative_to(ROOT))


def regular_files(root):
    return [path for path in sorted(Path(root).rglob('*'))
            if path.is_file() and '__pycache__' not in path.parts and path.suffix != '.pyc']


def inventory(paths):
    return {relative(path): bind(path) for path in paths}


def check_inventory(items):
    for name, expected in items.items():
        if bind(ROOT / name) != expected:
            raise AssertionError('Bound file changed: ' + name)


def frozen_bindings(values):
    result = {}
    for name, expected in values.items():
        value = bind(ROOT / name)
        digest = expected['sha256'] if isinstance(expected, dict) else expected
        if value['sha256'] != digest:
            raise AssertionError('Frozen binding changed: ' + name)
        result[name] = value
    return result


def resolve_publication(manifest):
    manifest = Path(manifest).resolve()
    declaration = load(manifest)
    if declaration.get('iteration', ITERATION) != ITERATION or not declaration.get('files'):
        raise ValueError('A nonempty I114 final publication manifest is required')
    resolved = {}
    for name, expected in declaration['files'].items():
        candidates = {path.resolve() for path in (ROOT / name, BASE / name, manifest.parent / name)}
        # Final media manifests also bind outside-BASE ROOT-relative reading
        # process/audit receipts. Media/PDF payload scope is checked by callers.
        matches = [path for path in candidates if path.is_relative_to(ROOT) and path.is_file()
                   and bind(path) == expected]
        if len(matches) != 1:
            raise ValueError('Publication member has no unique unchanged file: ' + name)
        resolved[name] = matches[0]
    return declaration, resolved


def report_cases(report, jobs):
    wanted = set(jobs)
    if isinstance(report.get('cases'), dict):
        result = report['cases']
    elif len(wanted) == 1 and report.get('case_id') in wanted:
        result = {report['case_id']: report}
    else:
        raise ValueError('Report does not identify the frozen cases')
    if set(result) != wanted:
        raise ValueError('Report case set differs from the frozen protocol')
    for name, value in result.items():
        if len(value.get('performance_checks', [])) != 12:
            raise ValueError('Original twelve application checks required: ' + name)
    return result


def add_regular(tar, path, name):
    """Store file payload as a regular member, including any resolved symlink."""
    path = Path(path)
    info = tarfile.TarInfo(name)
    stat = path.stat()
    info.size, info.mode, info.mtime = stat.st_size, stat.st_mode & 0o777, stat.st_mtime
    with path.open('rb') as stream:
        tar.addfile(info, stream)


def verify_tar(path, expected):
    with tarfile.open(path, 'r:gz') as archive:
        members = archive.getmembers()
        if len(members) != len(expected) or {item.name for item in members} != set(expected):
            raise AssertionError('Archive inventory differs')
        for item in members:
            if not item.isfile():
                raise AssertionError('Expected regular payload member: ' + item.name)
            digest = hashlib.sha256()
            with archive.extractfile(item) as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b''):
                    digest.update(block)
            if item.size != expected[item.name]['bytes'] or digest.hexdigest() != expected[item.name]['sha256']:
                raise AssertionError('Archive member differs: ' + item.name)
    return len(members)


def verify_root_go(path):
    value = load(path)
    if value.get('iteration') != ITERATION or not str(value.get('decision', '')).startswith('GO'):
        raise ValueError('Explicit I114 root preservation/delivery GO receipt required')
    return value
