#!/usr/bin/env python3
"""I-119: summarize prior I-117 recovery timing and command-limit evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np

ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'AGENTS.md').exists())
DEFAULT_REPORT = ROOT / 'docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/report.json'
INPUT_NAMES = ['shaft', 'shell_A', 'shell_B', 'belt_A', 'belt_B']


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def binding(path):
    path = path.resolve()
    return dict(path=str(path.relative_to(ROOT)), bytes=path.stat().st_size, sha256=sha(path))


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def timing(rows):
    values = np.asarray([r['settling_s'] for r in rows if r['outcome'] == 'settled'])
    assert len(values)
    q = np.quantile(values, [0, .5, .9, .95, 1], method='linear')
    worst = max((r for r in rows if r['outcome'] == 'settled'), key=lambda r: r['settling_s'])
    return dict(valid_histories=len(rows), successful_histories=len(values),
                upright_unsettled=sum(r['outcome'] == 'upright_unsettled' for r in rows),
                successful_nominal_histories=sum(r['nominal'] and r['outcome'] == 'settled' for r in rows),
                conditional_on_success=True,
                quantile_method='NumPy linear interpolation',
                seconds=dict(zip(['minimum', 'median', 'p90', 'p95', 'maximum'], map(float, q))),
                slowest_successful_case_id=worst['case_id'])


def saturation(rows):
    applied = np.asarray([r['applied_limit_seconds'] for r in rows])
    requested = np.asarray([r['requested_clip_seconds'] for r in rows])
    return dict(valid_histories=len(rows),
                any_applied_limit_histories=int(np.count_nonzero(applied.max(axis=1) > 0)),
                requested_clipping_histories=int(np.count_nonzero(requested.max(axis=1) > 0)),
                applied_limit_history_counts_by_input=dict(zip(INPUT_NAMES, map(int, np.sum(applied > 0, axis=0)))),
                maximum_applied_limit_seconds_in_one_episode_by_input=dict(zip(INPUT_NAMES, map(float, applied.max(axis=0)))),
                maximum_requested_clipping_seconds_in_one_episode_by_input=dict(zip(INPUT_NAMES, map(float, requested.max(axis=0)))),
                largest_normalized_applied_command=max(r['largest_normalized_applied_command'] for r in rows),
                note='Counts by actuator overlap. Durations refer to each actuator separately; they are not summed into wall-clock saturation time.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--input', type=Path, default=DEFAULT_REPORT)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    frozen = args.output / 'executed_analyze_supplemental.py'
    shutil.copyfile(__file__, frozen)
    data = json.loads(args.input.read_text())
    valid = [c for c in data['cases'] if c.get('completed_horizon', False)]
    assert len(data['cases']) == 468 and len(valid) == 465
    assert len({c['case']['case_id'] for c in data['cases']}) == 468
    summary_paths = [Path(c['source_summary']) for c in valid]
    source_paths = [ROOT / 'docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/executed_analyze-recovery-region.py',
                    ROOT / 'results/recovery_region_20261201/candidate_prepare_stage01/source/scripts/run-recovery-region.py',
                    ROOT / 'results/recovery_region_20261201/rate_prepare_stage02/source/scripts/run-recovery-region.py']
    registration = dict(iteration='I-119', scope='Read existing reduced report and matching logger summaries; no simulator or raw trajectory is advanced.',
                        inputs=[binding(args.input), *[binding(p) for p in source_paths], *[binding(p) for p in summary_paths]],
                        executed_source=binding(frozen), new_physics_episodes=0)
    write(args.output / 'registered_before_analysis.json', registration)
    records = []
    max_time_difference = 0.
    max_limit_difference = 0.
    for c, path in zip(valid, summary_paths):
        summary = json.loads(path.read_text())
        case = c['case']
        assert summary['case_id'] == case['case_id'] and summary['outcome'] == c['outcome']
        assert summary['recorded_rows'] == c['rows'] == 2001
        assert summary['final_window_rows'] == c['final_window_rows'] == 401
        t = c['sustained_through_end_start_s']
        assert (t is None) == (summary['settling_time_s'] is None)
        if t is not None:
            delta = abs(t - summary['settling_time_s'])
            max_time_difference = max(max_time_difference, delta)
            assert delta < 1e-8 and 0 <= t <= 8 + 1e-8
        applied = np.asarray(c['limit_time_s_by_input'])
        logged = np.asarray(summary['input_limit_time_s'])
        assert applied.shape == logged.shape == (5,)
        delta = float(max(abs(applied - logged)))
        max_limit_difference = max(max_limit_difference, delta)
        assert delta < 1e-8
        records.append(dict(case_id=case['case_id'], support=case['support'], views=case['views'],
                            nominal=case['nominal'], roll_deg=case['roll_deg'], pitch_deg=case['pitch_deg'],
                            roll_rate_deg_s=case['roll_rate_deg_s'], outcome=c['outcome'],
                            settling_s=t, applied_limit_seconds=applied.tolist(),
                            requested_clip_seconds=summary['saturated_requested_time_s'],
                            largest_normalized_applied_command=c['largest_normalized_applied_input'],
                            failed_criteria=c['failed_criteria']))
    subsets = dict(all_unique=records,
                   tilt=[r for r in records if 'tilt' in r['views']],
                   new_nonzero_rate=[r for r in records if r['roll_rate_deg_s'] != 0],
                   tilt_excluding_nominal=[r for r in records if 'tilt' in r['views'] and not r['nominal']])
    assert len(subsets['tilt']) == 321 and len(subsets['new_nonzero_rate']) == 144
    report = dict(iteration='I-119', status='analyzed', new_physics_episodes=0,
        selected_unique_starts=468, valid_histories=465, invalid_startups=3,
        outcome_counts=dict(Counter(r['outcome'] for r in records)),
        counting='465 primary valid histories once; excludes separate diagnostic. Rate-view18zero-rate overlaps are not extra histories.',
        settling_definition='Earliest recorded time from which all four fixed body/task inequalities remain true through10s. Reported only for successful runs; 5ms resolution. Not proof of indefinite future settling.',
        conditions=data['conditions'], criteria=data['criteria'],
        timing={name: timing(rows) for name, rows in subsets.items()},
        timing_by_initial_support={support: timing([r for r in records if r['support'] == support]) for support in ['shell_A','shell_B','belt_A','belt_B']},
        actuator_limits={name: saturation(rows) for name, rows in subsets.items()},
        actuator_limits_by_outcome={outcome: saturation([r for r in records if r['outcome'] == outcome]) for outcome in ['settled','upright_unsettled']},
        failed_criteria_counts=dict(Counter(k for r in records if r['outcome']=='upright_unsettled' for k in r['failed_criteria'])),
        verification=dict(logger_reducer_settling_time_max_difference_s=max_time_difference,
                          logger_reducer_applied_limit_time_max_difference_s=max_limit_difference,
                          checked_logger_summaries=465),
        caveats=['Successful-run quantiles exclude22upright-unsettled histories and3invalidstartup gaps; do not present as unconditional recovery probability or all-start timing.',
                 'Four nominal starts may have zero settlingtime; explicitly reported sensitivity excludes them.',
                 'Applied-limit equality uses existing analyzer tolerance1e-8 in normalized units; logger uses1e-12 physical units; counts agree in these records.',
                 'Requested clipping is exceedance of applied caps in held command intervals, not measured physical motor capability.',
                 'Command-limit incidence is descriptive and does not establish why a case did or did not settle.',
                 'Ideal state measurements, assumed geometry/masses/friction, flatground and Earthgravity; no robustness or hardware claim.'])
    write(args.output / 'report.json', report)
    write(args.output / 'case_metrics.json', records)
    fields=['case_id','support','roll_deg','pitch_deg','roll_rate_deg_s','nominal','outcome','settling_s','largest_normalized_applied_command']
    with (args.output / 'case_metrics.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        writer.writeheader()
        writer.writerows({k:r[k] for k in fields} for r in records)
    write(args.output / 'artifact_manifest.json',dict(iteration='I-119',files=[binding(p) for p in sorted(args.output.iterdir()) if p.is_file()]))
    print(json.dumps(dict(status='analyzed',timing=report['timing'],verification=report['verification']),indent=2))


if __name__ == '__main__':
    main()
