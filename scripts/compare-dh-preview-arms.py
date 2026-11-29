"""Compare arms of run-dh-preview-mobility.py outputs over a seed ensemble.

Reads one or more output directories (``<output>/<case>_s<seed>_p<phase>/<arm>/``)
and reports, per arm:

- completion, physical stops and original-gate passes;
- median moving RMS, with paired two-sided exact sign tests between arms. These
  are small-sample screens, not proofs;
- failing gates per run;
- end-of-run settling over the last 1 s: attitude, speed, tilt rate and yaw
  rate against the ``settled`` limits;
- the error of the normal the controller used against the true ground normal.
  This is evaluation only; it is logged as ``estimated_normal`` and ``ground_normal``.

flat_circle terrain does not depend on the seed, so it counts once (lowest seed
present). Jobs at the first start phase form the main table; other phases are
listed separately. Summary metrics come from summary.json, which is computed
from the double-precision log; rollouts are single precision.

  python scripts/compare-dh-preview-arms.py --runs results/dh_preview/a results/dh_preview/b \\
      --output results/dh_preview/comparison
"""
import argparse
from collections import defaultdict
import json
from math import comb
from pathlib import Path
import re
import statistics

import numpy as np

TAG = re.compile(r'^(?P<case>.+)_s(?P<seed>\d+)_p(?P<phase>[+-]\d+\.\d+)$')
SETTLE = dict(attitude_deg=1., speed_m_s=.03, rate_rad_s=.08)  # mobility 'settled' limits


def sign_test(wins, losses):
    n = wins+losses
    if n == 0:
        return float('nan')
    return min(1., 2*sum(comb(n, i) for i in range(min(wins, losses)+1))/2**n)


def tail(rollout):
    t = rollout['time_s']
    last = t >= t[-1]-1.
    rates = rollout['qvel'][last, 3:6].astype(float)
    return dict(attitude_deg=float(np.degrees(rollout['attitude_error_rad'][last]).max()),
                speed_m_s=float(np.linalg.norm(rollout['qvel'][last, :2], axis=1).max()),
                tilt_rate_rad_s=float(np.linalg.norm(rates[:, :2], axis=1).max()),
                yaw_rate_rad_s=float(np.abs(rates[:, 2]).max()))


def normal_error_deg(rollout):
    used, true = rollout['estimated_normal'].astype(float), rollout['ground_normal'].astype(float)
    used /= np.linalg.norm(used, axis=1, keepdims=True)
    true /= np.linalg.norm(true, axis=1, keepdims=True)
    return np.degrees(np.arccos(np.clip(np.sum(used*true, axis=1), -1., 1.)))


def collect(directories):
    runs = {}
    for directory in directories:
        for job in sorted(Path(directory).iterdir()):
            match = TAG.match(job.name)
            if not match:
                continue
            for arm_dir in sorted(p for p in job.iterdir() if (p/'summary.json').exists()):
                key = (match['case'], int(match['seed']), float(match['phase']), arm_dir.name)
                if key in runs:
                    raise ValueError(f'Duplicate run {key} in {directory}')
                summary = json.loads((arm_dir/'summary.json').read_text())
                rollout = dict(np.load(arm_dir/'rollout.npz'))
                errors = normal_error_deg(rollout)
                runs[key] = dict(completed=bool(summary['completed']), failure=summary['failure'],
                                 passed=bool(summary['mobility']['passed']),
                                 gates=[k for k, v in summary['mobility']['gates'].items() if not v],
                                 rms_mm=1000*summary['tracking']['rms_error_while_moving_m'],
                                 tail=tail(rollout) if summary['completed'] else None,
                                 normal_error=dict(median=float(np.median(errors)),
                                                   p95=float(np.percentile(errors, 95)), max=float(errors.max())))
    return runs


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--runs', nargs='+', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--arms', nargs='+', help='order of arms in the tables (default: all found)')
    args = parser.parse_args()
    runs = collect(args.runs)
    arms = args.arms or sorted({k[3] for k in runs})
    phases = sorted({k[2] for k in runs})
    main_phase = .3 if .3 in phases else phases[0]
    flat_seed = min((k[1] for k in runs if k[0] == 'flat_circle'), default=None)
    jobs = sorted({k[:3] for k in runs if not (k[0] == 'flat_circle' and k[1] != flat_seed)})
    main_jobs = [j for j in jobs if j[2] == main_phase and all(j+(a,) in runs for a in arms)]
    extra_jobs = [j for j in jobs if j[2] != main_phase and all(j+(a,) in runs for a in arms)]
    lines = ['# DH-preview arms: seed-ensemble comparison', '',
             f'{len(main_jobs)} distinct jobs at start phase {main_phase:+.2f} rad (flat_circle counted once); '
             'original gates. Paired RMS uses jobs that both arms completed.', '',
             '| arm | completed | physical stops | passed | moving RMS median mm | ' +
             ' | '.join(f'paired RMS vs {b}: lower/higher (p)' for b in arms) + ' |',
             '|---|---:|---:|---:|---:|' + '---|'*len(arms)]
    totals = {}
    for a in arms:
        rows = [runs[j+(a,)] for j in main_jobs]
        done = [r for r in rows if r['completed']]
        totals[a] = dict(n=len(rows), completed=len(done), stops=len(rows)-len(done),
                         passed=sum(r['passed'] for r in rows),
                         rms_median_mm=statistics.median(r['rms_mm'] for r in done) if done else float('nan'))
        cells = []
        for b in arms:
            if a == b:
                cells.append('n/a')
                continue
            pairs = [(runs[j+(a,)]['rms_mm'], runs[j+(b,)]['rms_mm']) for j in main_jobs
                     if runs[j+(a,)]['completed'] and runs[j+(b,)]['completed']]
            wins, losses = sum(x < y for x, y in pairs), sum(x > y for x, y in pairs)
            totals[a][f'vs_{b}'] = [wins, losses, sign_test(wins, losses)]
            cells.append(f'{wins}/{losses} ({sign_test(wins, losses):.2g})')
        t = totals[a]
        lines.append(f"| {a} | {t['completed']}/{t['n']} | {t['stops']} | {t['passed']}/{t['n']} | "
                     f"{t['rms_median_mm']:.1f} | " + ' | '.join(cells) + ' |')
    lines += ['', '## Per case', '', '| case | ' + ' | '.join(arms) + ' |', '|---|' + '---|'*len(arms)]
    for case in sorted({j[0] for j in main_jobs}):
        cells = []
        for a in arms:
            rows = [runs[j+(a,)] for j in main_jobs if j[0] == case]
            done = [r['rms_mm'] for r in rows if r['completed']]
            cells.append(f"pass {sum(r['passed'] for r in rows)}/{len(rows)}, stop {len(rows)-len(done)}, "
                         f"RMS {statistics.median(done) if done else float('nan'):.0f} mm")
        lines.append(f'| {case} | ' + ' | '.join(cells) + ' |')

    def cell(run):
        if not run['completed']:
            return 'STOP'
        return f"{run['rms_mm']:.1f} " + ('P' if run['passed'] else 'F: '+','.join(run['gates']))
    lines += ['', '## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)', '',
              '| case | seed | phase | ' + ' | '.join(arms) + ' |', '|---|---:|---:|' + '---|'*len(arms)]
    for j in main_jobs+extra_jobs:
        lines.append(f'| {j[0]} | {j[1]} | {j[2]:+.2f} | ' + ' | '.join(cell(runs[j+(a,)]) for a in arms) + ' |')
    lines += ['', '## End of run: last 1 s against the settle limits (completed runs, all phases)', '',
              '| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |',
              '|---|---:|---:|---:|---:|---:|']
    settling = {}
    for a in arms:
        done = [(j, runs[j+(a,)]['tail']) for j in main_jobs+extra_jobs if runs[j+(a,)]['completed']]
        rocking = [j for j, m in done if m['attitude_deg'] > SETTLE['attitude_deg'] or m['speed_m_s'] > SETTLE['speed_m_s']
                   or m['tilt_rate_rad_s'] > SETTLE['rate_rad_s']]
        yaw = [j for j, m in done if j not in rocking and m['yaw_rate_rad_s'] > SETTLE['rate_rad_s']]
        settling[a] = dict(completed=len(done), rocking=[f'{c}_s{s}_p{p:+.2f}' for c, s, p in rocking],
                           yaw_only=[f'{c}_s{s}_p{p:+.2f}' for c, s, p in yaw])
        worst_att = max((m['attitude_deg'] for _, m in done), default=float('nan'))
        worst_speed = max((m['speed_m_s'] for _, m in done), default=float('nan'))
        lines.append(f'| {a} | {len(done)} | {len(rocking)} | {len(yaw)} | {worst_att:.2f} | {worst_speed:.3f} |')
    for a in arms:
        if settling[a]['rocking']:
            lines.append(f"\n{a} outside limits: " + ', '.join(settling[a]['rocking']))
    lines += ['', '## Normal used by the controller vs true ground normal (evaluation only)', '',
              '| arm | median of run medians deg | worst run p95 deg | worst sample deg |', '|---|---:|---:|---:|']
    for a in arms:
        errs = [runs[j+(a,)]['normal_error'] for j in main_jobs+extra_jobs]
        lines.append(f"| {a} | {statistics.median(e['median'] for e in errs):.3f} | "
                     f"{max(e['p95'] for e in errs):.3f} | {max(e['max'] for e in errs):.2f} |")
    lines += ['', 'Sign tests are small-sample screens. The normal error of the native arm is its own estimate.']
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'COMPARISON.md').write_text('\n'.join(lines)+'\n')
    (args.output/'comparison.json').write_text(json.dumps(dict(
        arms=arms, main_phase=main_phase, totals=totals, settling=settling,
        runs={f'{k[0]}_s{k[1]}_p{k[2]:+.2f}/{k[3]}': v for k, v in runs.items()}), indent=1))
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
