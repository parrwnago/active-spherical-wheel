"""Existing I95 R consumer-path audit for a proposed state-preserving rewrite."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np

ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
R=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/straight_m100_R'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def main():
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
    precision=R/'child/campaign/runs/straight_m100_N/precision.npz';features=R/'feature_rows.jsonl'
    files=[precision,features,ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'results/gap_recovery_and_reference_20261128/reference/adapter.py']
    (out/'registered_before_arrays.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in files},selection='All original45s Rrows: changed-reference vs touching/fade; propagate whether the last touching held vref was modified until next touching row. No candidate/dynamics or new controller calls.'),indent=2)+'\n')
    with np.load(precision,allow_pickle=False) as z:t=z['time_s'];loads=z['exact_estimated_support_loads_N'];fade=z['exact_drive_fade']
    changed=np.zeros(len(t),bool)
    for i,line in enumerate(features.open()):
        row=json.loads(line);assert abs(row['time_s']-t[i])<1e-8
        d=row['feature'];changed[i]=not np.array_equal(d['native_joint_reference_rad_s'],d['used_joint_reference_rad_s'])
    touching=loads.sum(axis=1)>.001;held_modified=False;possible=[]
    for i in range(len(t)):
        if touching[i]:held_modified=bool(changed[i])
        elif held_modified:possible.append(i)
    def times(mask):return [float(x) for x in t[mask]]
    result=dict(scope='Existing R internal-state consumer reachability only, not an alternative controller or a physical comparison.',
        modified_reference_rows=int(changed.sum()),first_modified_s=float(t[changed][0]),last_modified_s=float(t[changed][-1]),
        modified_rows_without_inferred_contact=times(changed&~touching),modified_rows_with_fade_below_one=times(changed&(fade<1.)),
        dropout_rows_reusing_modified_held_reference=[float(t[i]) for i in possible],
        total_no_inferred_contact_rows=int((~touching).sum()),total_fade_below_one_rows=int((fade<1.).sum()),
        observed_min_fade=float(fade.min()),
        source_fact='For shaft_error=rolling, material shaft target is overwritten by x/R-pitch; shell angle errors zero. Synchronization reads measured state/records/plane, not nominal_joints. Modified nominal integration alone is nonfunctional in this mode.',
        limitation='This does not test floating-point arithmetic equivalence of a torque-delta rewrite. Algebraically equivalent matrix-product ordering can differ by rounding and perturb contact histories; such differences do not establish an internal-state mechanism.')
    (out/'report.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))


if __name__=='__main__':main()
