"""Durable, observed-exit launcher for the fixed I112 private forecast audit.

Run only after root GO. This launches no Gazebo process and changes no settings.
"""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
import json
import os
import subprocess

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / 'results/bank_model_validation_20261129'
HERE = BASE / 'protocol'
COMMAND = [str(ROOT / 'build/tools/bin/micromamba'), 'run', '-p',
           str(ROOT / 'build/gazebo-env'), 'python',
           str(BASE / 'prediction/run_predictions.py'), '--registration',
           str(BASE / 'prediction/registered_stage02/registration.json'),
           '--run', '--output', str(BASE / 'prediction/completed_stage01')]


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write('\n')


def binding(path):
    data = path.read_bytes()
    return {'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest()}


def main():
    assert not (BASE / 'prediction/completed_stage01').exists()
    go = HERE / 'root_go_stage01.json'
    approval = json.loads(go.read_text())
    assert approval['go'] is True and approval['new_Gazebo_episodes'] == 0
    for name, expected in approval['files'].items():
        assert binding(ROOT / name) == expected, name
    env = dict(os.environ)
    for key in ['PYTHONPATH', 'LD_LIBRARY_PATH', 'LD_PRELOAD']:
        env.pop(key, None)
    env.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    save(HERE / 'prediction_launch.json', {
        'iteration': 'I-112', 'utc': datetime.now(timezone.utc).isoformat(),
        'command': COMMAND, 'root_go': binding(go),
        'scope': 'Private MuJoCo known-input forecast audit; no new Gazebo trajectory.'})
    with (HERE / 'prediction_stdout.log').open('x') as stdout, \
            (HERE / 'prediction_stderr.log').open('x') as stderr:
        result = subprocess.run(COMMAND, cwd=ROOT, env=env, stdout=stdout, stderr=stderr)
    save(HERE / 'prediction_observed_exit.json', {
        'iteration': 'I-112', 'utc': datetime.now(timezone.utc).isoformat(),
        'actual_exit_code': result.returncode, 'new_Gazebo_episodes': 0,
        'stdout': binding(HERE / 'prediction_stdout.log'),
        'stderr': binding(HERE / 'prediction_stderr.log'),
        'qualification': 'Process completion does not establish model adequacy.'})
    raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
