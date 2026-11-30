"""I114 saved-data IO and source binding; no plant or control mutation."""
from pathlib import Path
import hashlib, importlib.util, json, shutil, sys
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]

def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result

def bind(path):
    path = Path(path)
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return {'bytes': path.stat().st_size, 'sha256': digest.hexdigest()}

def clean(value):
    if isinstance(value, dict):
        return {str(key): clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]
    if isinstance(value, np.ndarray):
        return clean(value.tolist())
    if isinstance(value, np.generic):
        return clean(value.item())
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value

def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(clean(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')

def arrays(path, keys=None):
    with np.load(path, allow_pickle=False) as archive:
        return {key: archive[key].copy() for key in (archive.files if keys is None else keys)}

def snapshot(registration, paths, scope, inputs=()):
    registration = Path(registration)
    registration.parent.mkdir(parents=True, exist_ok=False)
    paths = sorted(set(Path(path).resolve() for path in paths))
    value = dict(iteration='I-114', sources={str(path.relative_to(ROOT)): bind(path) for path in paths},
                 inputs={str(Path(path).resolve().relative_to(ROOT)): bind(path) for path in inputs},
                 scope=scope, new_case_arrays_opened=False)
    save(registration, value)
    for path in paths:
        destination = registration.parent / 'source' / path.relative_to(ROOT)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, destination)
    return value

def verify(registration):
    value = json.loads(Path(registration).read_text())
    for name, expected in {**value['sources'], **value.get('prior_inputs', {}), **value.get('inputs', {})}.items():
        if bind(ROOT / name) != expected:
            raise AssertionError('Registered source/input changed: ' + name)
    return value

def registered_sources():
    """Bind proven imported helper stack and all own consumers before physics."""
    old = json.loads((ROOT / 'results/baseline_demonstration_suite_20261129/protocol/frozen_stage01/protocol.json').read_text())
    paths = [ROOT / name for name in old['source_sha256']]
    for folder in ['evaluation', 'verification', 'publication', 'fixture']:
        paths.extend(path for path in (BASE / folder).glob('*.py'))
        paths.extend(path for path in (BASE / folder).glob('*.json'))
    return paths

def consumer_inputs():
    definitions=json.loads((BASE/'evaluation/definitions.json').read_text())
    directory=BASE/definitions['static_validation_relative']
    inputs=[path for path in directory.iterdir() if path.is_file() and path.suffix in ['.json','.npz','.png','.obj']]
    prior=ROOT/'results/baseline_demonstration_suite_20261129/campaign/mars_straight_N'
    inputs += [prior/'precision.npz',prior/'runtime_before_physics.json']
    return inputs

def input_files(case):
    case = Path(case)
    names = ['precision.npz', 'held_inputs.npz', 'rollout.npz', 'summary.json', 'outcome.json',
             'runtime_before_physics.json', 'ground_verification_before_episode.json',
             'capacity_before_controller.json', 'lifecycle_receipt.json', 'capture_receipt.json',
             'protocol.json', 'artifact_manifest.json', 'workspace/flat/control_schedule.npz',
             'workspace/flat/model_config.json', 'workspace/mirror/model_config.json',
             'workspace/gazebo/mirror/model_config.json']
    return [case / name for name in names] + [case.parent / 'processes' / case.name / 'observed_exit.json']

def timing(definitions, path):
    start, stop, end = definitions['start_s'], definitions['moving_end_s'], definitions['end_s']
    return dict(definitions, final_start_s=end - definitions['final_span_s'],
                expected_complete_rows=round(end / .005) + 1,
                goal_xy_m=np.asarray(path(stop)[0]), start_xy_m=np.asarray(path(0.)[0]),
                windows_s={'whole': [0., end], 'moving': [start, stop],
                           'goal': [stop, end], 'final': [end - definitions['final_span_s'], end]})
