"""Verify I87 R is unchanged historical context, never a third I88 run."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import json
import shutil

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]
OLD_REPORT = ROOT/'results/native_rate_ablation_20261128/evaluation/completed_stage01/report.json'


def binding(path):
    return dict(bytes=path.stat().st_size, sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--canonical', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    frozen = BASE/'verification/context_frozen_before_arrays.json'
    for name, expected in json.loads(frozen.read_text())['files'].items():
        assert binding(ROOT/name) == expected, name
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    canonical = args.canonical.resolve()/'report.json'
    paths = (Path(__file__).resolve(), frozen, OLD_REPORT, canonical)
    inputs = {str(path.relative_to(ROOT)): binding(path) for path in paths}
    save(output/'registered_before_json_reads.json', dict(iteration='I-88 historical context verification',
        utc=datetime.now(timezone.utc).isoformat(), files=inputs, no_array_or_physics_execution=True))
    shutil.copyfile(Path(__file__).resolve(), output/'verify_context.py')
    old, current = [json.loads(path.read_text()) for path in (OLD_REPORT, canonical)]
    assert set(current['cases']) == set(current['metrics']) == {'N', 'S'}
    context = current['historical']
    assert context['iteration'] == 'I-87' and context['arm'] == 'R'
    assert context['historical_decision_unchanged'] and context['no_new_third_physical_run']
    assert context['metrics'] == old['metrics']['R']
    assert context['original_decision'] == old['decision']['status'] == 'STOP_CANDIDATE'
    for name, expected in inputs.items():
        assert binding(ROOT/name) == expected, name
    save(output/'report.json', dict(iteration='I-88 historical context verification', passed=True,
        fresh_arms=['N', 'S'], historical_arm='I-87 R', historical_metrics_unchanged=True,
        historical_decision_unchanged=True, no_new_third_run=True, no_new_test_count=True))
    save(output/'artifact_manifest.json', dict(files={path.name: binding(path)
        for path in output.iterdir() if path.is_file()}))
    print(json.dumps(dict(passed=True, fresh_arms=['N', 'S'], historical='I-87 R')))


if __name__ == '__main__':
    main()
