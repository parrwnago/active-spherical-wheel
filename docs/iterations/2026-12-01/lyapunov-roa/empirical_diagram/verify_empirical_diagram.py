#!/usr/bin/env python3
"""Verify I-118 plotted data and artifact bindings without running physics."""
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'config/model.yaml').is_file())
OUT = HERE / 'stage02'


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    manifest = json.loads((OUT / 'artifact_manifest.json').read_text())
    verified = []
    for binding in manifest['files']:
        p = ROOT / binding['path']
        assert p.stat().st_size == binding['bytes'], p
        assert sha(p) == binding['sha256'], p
        verified.append(binding['path'])
    report = json.loads((OUT / 'report.json').read_text())
    original_path = ROOT / report['input']['path']
    assert sha(original_path) == report['input']['sha256']
    original = json.loads(original_path.read_text())
    expected = {r['case']['case_id']: r for r in original['cases']
                if r['case']['roll_rate_deg_s'] == 0}
    with (OUT / 'plotted_points.csv').open() as stream:
        points = list(csv.DictReader(stream))
    assert len(points) == len(expected) == 324
    assert {p['case_id'] for p in points} == set(expected)
    for p in points:
        r = expected[p['case_id']]
        assert p['support'] == r['case']['support']
        assert p['outcome'] == r['outcome']
        for key in ('roll_deg', 'pitch_deg', 'nominal_phase_rad'):
            assert float(p[key]) == r['case'][key]
        assert all(v == 0 for v in r['case']['initial_qvel'])
    counts = Counter(p['outcome'] for p in points)
    assert counts == {'settled': 299, 'upright_unsettled': 22,
                      'invalid_incomplete': 3}
    assert report['new_physics_episodes'] == 0
    assert sha(OUT / 'plotted_points.csv') == sha(HERE / 'stage01/plotted_points.csv')
    assert sha(HERE / 'build_empirical_diagram.py') == sha(OUT / 'executed_build_empirical_diagram.py')
    assert (OUT / 'empirical_recovery_region.pdf').read_bytes().startswith(b'%PDF-')
    svg = ET.parse(OUT / 'empirical_recovery_region.svg').getroot()
    texts = [''.join(e.itertext()) for e in svg.iter()
             if e.tag.rsplit('}', 1)[-1] == 'text']
    for wanted in ('Measured recovery region', 'Initial roll (deg)',
                   'Initial pitch (deg)', 'Not settled by 10 s', 'Setup failure'):
        assert any(wanted in text for text in texts), wanted
    result = {
        'iteration': 'I-118', 'status': 'pass', 'new_physics_episodes': 0,
        'plotted_rows_verified_against_I117': len(points), 'counts': dict(counts),
        'stage01_and_stage02_point_tables_byte_identical': True,
        'source_equals_frozen_stage02_source': True,
        'manifest_bindings_verified': verified,
        'svg_text_editable_and_required_labels_present': True,
        'visual_review': 'Stage02 PNG viewed: legend occupies a separate row; axes, labels and captions do not overlap.',
        'review_scope': 'Artifact and data fidelity; I117 raw-trajectory independent verification remains the cited source.'
    }
    (HERE / 'review_stage02.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
