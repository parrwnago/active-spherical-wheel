"""I94 native force context, including admitted zero-pressure tangential rows.

Supplementary interpretation at old I92 frames, not a new benefit gate.
"""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
RUN = HERE.parent / 'campaign/native45_stage01'
INPUTS = [RUN / 'substeps.npz', RUN / 'parity_receipt.json', RUN / 'hold_rows.jsonl']
FAMILIES = ['shell_A', 'shell_B', 'belt_A', 'belt_B', 'body']
TAG_TO_FAMILY = [0, 1, 2, 3, 0, 1, 4]


def binding(p): return {'bytes': p.stat().st_size, 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}


def write(p, value):
    with p.open('x') as f: json.dump(value, f, indent=2, allow_nan=False); f.write('\n')


def main():
    out = HERE / 'native_force_context_stage01'; out.mkdir(exist_ok=False)
    write(out / 'registered_before_arrays.json', {
        'utc': datetime.now(timezone.utc).isoformat(), 'iteration': 'I-94',
        'source': {str(Path(__file__).relative_to(ROOT)): binding(Path(__file__))},
        'inputs': {str(p.relative_to(ROOT)): binding(p) for p in INPUTS},
        'selection': 'Known I92 frame35.4 and bracketing28.115,30,38.4,40 seconds; fixed30–38s window.',
        'force_rule': 'Sum ALL admitted signed force vectors, including zero-normal tangent rows; pressure used only for load/centroid descriptions.',
        'scope': 'Supplementary force interpretation after unchanged native completion; no change to primary benefit definitions or treatment.'})
    assert json.loads((RUN / 'parity_receipt.json').read_text())['passed']
    with np.load(RUN / 'substeps.npz', allow_pickle=False) as z: a = {k: z[k].copy() for k in z.files}
    rows = a['contact_rows']; normals = rows[:, 4:7]; forces = rows[:, 7:10]
    raw_normal = np.einsum('ni,ni->n', normals, forces)
    tangent = forces - raw_normal[:, None] * normals
    magnitude = np.linalg.norm(tangent, axis=1)
    admitted = rows[:, 12] >= .5
    # Match bridge tag IDs explicitly; do not infer a motor from pressure alone.
    tags = rows[:, 0].astype(int); family = np.array(TAG_TO_FAMILY)[tags]
    hook = [json.loads(line) for line in (RUN / 'hold_rows.jsonl').read_text().splitlines()]
    snapshots = []
    for target in [28.115, 30., 35.4, 38.4, 40.]:
        j = int(np.argmin(abs(a['time_s'] - target))); assert abs(a['time_s'][j] - target) < 1e-8
        begin, end = a['contact_offsets'][j:j+2]; ids = np.arange(begin, end)
        groups = {}
        for f, name in enumerate(FAMILIES):
            keep = ids[admitted[ids] & (family[ids] == f)]
            pressure = np.maximum(raw_normal[keep], 0.)
            groups[name] = dict(admitted_rows=int(len(keep)), pressure_sum_N=float(pressure.sum()),
                force_world_N=forces[keep].sum(axis=0).tolist(),
                tangent_vector_world_N=tangent[keep].sum(axis=0).tolist(),
                tangent_magnitude_sum_N=float(magnitude[keep].sum()),
                zero_pressure_nonzero_tangent_rows=int(np.sum((abs(raw_normal[keep]) <= 1e-8) & (magnitude[keep] > 1e-8))),
                zero_pressure_nonzero_tangent_world_N=tangent[keep[(abs(raw_normal[keep]) <= 1e-8) & (magnitude[keep] > 1e-8)]].sum(axis=0).tolist())
        k = min(range(len(hook)), key=lambda i: abs(hook[i]['time_s'] - target))
        snapshots.append(dict(time_s=float(a['time_s'][j]), groups=groups,
            actual_held_input=a['held_input'][j].tolist(), hold_start_s=float(a['control_start_time_s'][j]),
            state_after_last_solve=a['bridge_state'][j].tolist(),
            admitted_contact_rows=rows[ids[admitted[ids]]].tolist(),
            nonadmitted_force_sum_world_N=forces[ids[~admitted[ids]]].sum(axis=0).tolist(),
            native_hold_requested=hook[k]['native_hold_axis'], passed_hold_axis=hook[k]['passed_hold_axis']))
    # Whole fixed window retains all rows; no selective frame implies force absence.
    sample_times = np.repeat(a['time_s'], np.diff(a['contact_offsets']))
    in_window = (sample_times >= 30.-1e-8) & (sample_times <= 38.+1e-8) & admitted
    totals = {}
    for f, name in enumerate(FAMILIES):
        m = in_window & (family == f)
        ghost = m & (abs(raw_normal) <= 1e-8) & (magnitude > 1e-8)
        totals[name] = dict(admitted_rows=int(m.sum()),
            force_magnitude_max_N=float(np.max(np.linalg.norm(forces[m], axis=1))) if m.any() else 0.,
            pressure_max_N=float(np.max(np.maximum(raw_normal[m], 0.))) if m.any() else 0.,
            zero_pressure_tangent_rows=int(ghost.sum()),
            zero_pressure_tangent_max_N=float(magnitude[ghost].max()) if ghost.any() else 0.)
    write(out / 'report.json', {'iteration': 'I-94', 'snapshots': snapshots,
        'all_admitted_rows_30_to_38s': totals,
        'limits': 'Exported last-solve force samples, not exact impulses. Zero-pressure tangential rows are reported, not automatically attributed to physical friction or assumed causal. No dynamics intervention in this reduction.'})
    write(out / 'artifact_manifest.json', {'files': {p.name: binding(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(json.dumps({'output': str(out), 'all_admitted_rows_30_to_38s': totals}))


if __name__ == '__main__': main()
