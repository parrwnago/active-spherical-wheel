"""I114 fixed primary/independent numeric agreement, never physics."""
from pathlib import Path
import argparse, json, sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'evaluation'))
import common as io

def run(a):
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    paths = [a.primary.resolve(), a.independent.resolve(), a.primary.resolve().with_name('signals.npz'), a.independent.resolve().with_name('signals.npz')]
    io.save(out / 'registered_before_reports_arrays.json', dict(iteration='I-114', source=io.bind(Path(__file__)), inputs={str(path.relative_to(io.ROOT)):io.bind(path) for path in paths}, absolute_tolerance=2e-9, relative_tolerance=1e-9,
        extremum_time_policy='Peak clocks must match; a floating near-tie is accepted only if each selected clock evaluates within numeric tolerance of the other signal maximum. Windows/gates/coverage unchanged.'))
    primary, independent = [json.loads(path.read_text()) for path in paths[:2]]
    ps, vs = [io.arrays(path) for path in paths[2:]]
    rows = []
    def compare(path, x, y):
        if isinstance(x, dict):
            assert isinstance(y, dict)
            for key in x:
                compare(path+'.'+key, x[key], y[key])
        elif isinstance(x, list):
            assert len(x) == len(y)
            for i, (xx, yy) in enumerate(zip(x, y)):
                compare(path+'.'+str(i), xx, yy)
        else:
            numeric = isinstance(x, (int, float)) and not isinstance(x, bool) and isinstance(y, (int, float)) and not isinstance(y, bool)
            error = abs(float(x)-float(y)) if numeric else None
            ok = error <= 2e-9+1e-9*abs(float(y)) if numeric else x == y
            tied = False
            if not ok and numeric and path.endswith('.peak_time_s'):
                _, window, field, _ = path.split('.')
                pstat, vstat = primary['windows'][window][field], independent['windows'][window][field]
                px, py = int(round(float(x)/.005)), int(round(float(y)/.005))
                tolerance = 2e-9+1e-9*max(abs(pstat['maximum']), abs(vstat['maximum']))
                tied = all(abs(series[field][index]-value) <= tolerance for series, index, value in [(ps, py, pstat['maximum']), (vs, px, vstat['maximum'])])
                ok = tied
            rows.append(dict(path=path, absolute_error=error, floating_extremum_tie=tied, passed=bool(ok)))
    for key in ['rows','end_s','complete_no_physical_failure','windows','window_coverage','performance_checks','performance_passed','final_window_censored','historical_world_z_final_passed']:
        compare(key, primary[key], independent[key])
    arrays = []
    assert set(ps) == set(vs)
    for key in sorted(ps):
        x, y = ps[key], vs[key]
        same = x.shape == y.shape and np.array_equal(np.isfinite(x), np.isfinite(y))
        good = np.isfinite(x)&np.isfinite(y) if same else np.zeros(0, bool)
        discrepancy = float(np.max(abs(x[good]-y[good]))) if good.any() else 0.
        ok = bool(same and np.all(abs(x[good]-y[good]) <= 2e-9+1e-9*abs(y[good])))
        arrays.append(dict(key=key, shape=list(x.shape), maximum_error=discrepancy, passed=ok))
    report = dict(iteration='I-114', all_agree=all(row['passed'] for row in rows+arrays), scalar_comparisons=len(rows), common_signal_arrays=len(arrays), maximum_scalar_discrepancy=max((row['absolute_error'] for row in rows if row['absolute_error'] is not None and not row['floating_extremum_tie']), default=0.),
        maximum_series_discrepancy=max(row['maximum_error'] for row in arrays), floating_extremum_ties=sum(row['floating_extremum_tie'] for row in rows), independent_integrity_pass=independent['evidence_valid'], rows=rows, series=arrays, no_new_physics=True)
    io.save(out / 'report.json', report)
    io.save(out / 'artifact_manifest.json', {path.name:io.bind(path) for path in out.iterdir() if path.is_file()})
    print(json.dumps({key:value for key,value in report.items() if key not in ['rows','series']}))
    assert report['all_agree'] and report['independent_integrity_pass']

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--primary', type=Path, required=True)
    parser.add_argument('--independent', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    run(parser.parse_args())
