"""Check I-119's displayed values and exports without advancing a simulator."""
from pathlib import Path
import ast
import collections
import hashlib
import json
import re

import numpy as np
from pypdf import PdfReader

ROOT = Path(__file__).resolve().parents[4]
BASE = Path(__file__).resolve().parent
OUT = BASE / 'poster/stage03'


def read(path):
    return json.loads(path.read_text())


values = read(OUT / 'displayed_values.json')
recovery = read(ROOT / 'docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/report.json')
contact = read(ROOT / 'docs/iterations/2026-12-01/poster-control-analysis/contact/revision04/report.json')
rows = [r for r in recovery['cases'] if 'tilt' in r['case']['views']]
counts = collections.Counter(r['outcome'] for r in rows)
assert (len(rows), counts['settled'], counts['upright_unsettled'], counts['invalid_incomplete']) == (324, 299, 22, 3)
for support, shown in values['recovery_tilt']['support_recovered_valid'].items():
    group = [r for r in rows if r['case']['support'] == support]
    assert shown == [sum(r['outcome'] == 'settled' for r in group),
                     sum(r['outcome'] in ['settled', 'upright_unsettled', 'fallen'] for r in group)]
times = [r['sustained_through_end_start_s'] for r in rows if r['outcome'] == 'settled']
assert len(times) == 299
assert np.median(times) == values['recovery_tilt']['conditional_successful_settling']['median_s']
assert np.quantile(times, .95) == values['recovery_tilt']['conditional_successful_settling']['p95_s']
estimate = contact['estimator']['0.05']
assert values['contact']['displayed_label_agreement_all_rows'] == estimate['all_rows_dominant_class_accuracy']
assert values['contact']['transition_agreement'] == estimate['transition_window_accuracy']
assert values['contact']['point_rmse_mm'] == estimate['point_error_mm']['rmse']
assert values['contact']['point_p95_mm'] == estimate['point_error_mm']['p95']
for name, scores in values['preview'].items():
    assert scores == contact['preview']['thresholds']['0.05'][name]['currently_truth_unloaded']
manifest = read(OUT / 'artifact_manifest.json')
for row in manifest['files'] + values['inputs'] + values['bound_raw_examples']:
    path = ROOT / row['path']
    assert path.stat().st_size == row['bytes']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['sha256']
assert (ROOT / 'scripts/build-poster-results-synthesis.py').read_bytes() == (OUT / 'executed_build-poster-results-synthesis.py').read_bytes()

pdfs = {}
tokens = {'poster_results_column.pdf': ['98.57', '92.84', 'Other initial physical states nominal', 'held geometry', '2.15', '3.23'],
          'methods_theory_box.pdf': ['Methods: LQR cost', 'normalized input deviation', '80 retained local models', 'nonlinear ROA']}
for name, expected in tokens.items():
    reader = PdfReader(OUT / name)
    assert len(reader.pages) == 1
    text = reader.pages[0].extract_text()
    for token in expected:
        assert token in text, (name, token)
    pdfs[name] = dict(pages=1, media_box=list(map(float, reader.pages[0].mediabox)), text_characters=len(text))

files = [ROOT / 'README.md', ROOT / 'ITERATION_LOG.md', ROOT / 'docs/iterations/2026-12-01/README.md', *BASE.rglob('README.md')]
links = 0
for path in files:
    for target in re.findall(r'\]\(([^\n)]+)\)', path.read_text()):
        if '://' in target or target.startswith('#'):
            continue
        target = target.split('#')[0].strip('<>')
        if target:
            assert (path.parent / target).exists(), (path, target)
            links += 1
ast.parse((ROOT / 'scripts/build-poster-results-synthesis.py').read_text())
report = dict(iteration='I-119', status='pass',
              scope='Displayed-value arithmetic, input/output hashes, source parity, local links and PDF parsing; no new physics or full-repository suite',
              recovery_counts=dict(counts), conditional_settling_median_s=float(np.median(times)),
              conditional_settling_p95_s=float(np.quantile(times, .95)),
              displayed_contact_and_preview_values_match_sources=True,
              artifact_hashes_checked=len(manifest['files']),
              input_hashes_checked=len(values['inputs']) + len(values['bound_raw_examples']),
              local_links_checked=links, pdf_checks=pdfs,
              executed_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              temporary_verification_dependency='pypdf in /tmp/poster_pdf_tools; repository dependencies unchanged')
(BASE / 'delivery_verification.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
