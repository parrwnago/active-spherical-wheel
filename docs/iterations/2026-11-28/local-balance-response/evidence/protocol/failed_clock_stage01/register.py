"""Freeze I90's conditional model-adequacy audit before prediction outcomes."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
I89=ROOT/'results/holding_feedforward_probe_20261128'
NATIVE=I89/'campaign/runs/N'
MIRROR=ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror'


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def main():
    out=BASE/'protocol/frozen_stage01'
    if out.exists():raise FileExistsError(out)
    sources={str(p.relative_to(ROOT)):binding(p)['sha256'] for p in sorted((ROOT/'src/spherical_wheel').rglob('*.py'))}
    inputs={}
    for folder in ('prediction','evaluation','verification','protocol'):
        paths=sorted((BASE/folder).glob('*.py'));assert paths,folder
        sources.update({str(p.relative_to(ROOT)):binding(p)['sha256'] for p in paths})
        for p in sorted((BASE/folder).glob('*.json')):sources[str(p.relative_to(ROOT))]=binding(p)['sha256']
        for p in sorted((BASE/folder).rglob('*.json')):
            if 'source' not in p.relative_to(BASE).parts:inputs[str(p.relative_to(ROOT))]=binding(p)['sha256']
    seal_path=I89/'campaign/outputs_sealed.json';seal=json.loads(seal_path.read_text())
    relative=[Path('child/campaign/runs/eight_m100_N')/name for name in ['precision.npz','rollout.npz']]
    relative += [Path(name) for name in ['substeps.npz','holding.npz','outcome.json','holding_receipt.json']]
    for rel in relative:
        p=NATIVE/rel;assert binding(p)==seal['files'][str(p.relative_to(I89))],p
        inputs[str(p.relative_to(ROOT))]=binding(p)['sha256']
    inputs[str(seal_path.relative_to(ROOT))]=binding(seal_path)['sha256']
    old_registration=I89/'protocol/frozen_stage01/registration.json'
    inputs[str(old_registration.relative_to(ROOT))]=binding(old_registration)['sha256']
    for p in sorted(MIRROR.rglob('*')):
        if p.is_file():inputs[str(p.relative_to(ROOT))]=binding(p)['sha256']
    settings=json.loads((BASE/'prediction/settings.json').read_text())
    definitions=json.loads((BASE/'evaluation/definitions.json').read_text())
    record=dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,prediction_settings=settings,definitions=definitions,
        baseline='I89 N exact I82 B060 prefix: original I76 eight, shaft phase -1 rad, yaw158deg, rough-stress Mars Gazebo/DART. Design/gains0.30m/s, operatingcaps0.60m/s.',
        question='Can the unchanged current-estimate local-plane model predict native held-input response adequately before a conditional coherent LQR recovery design?',
        boundary='Current exact simulated q/v, current inferred normal/point/load/friction, previous actual input for calibration, current emitted actual command for one5ms held forecast. No futureterrain/contacttruth/force/commands.',
        model='Existing unchanged EstimatedPlanePredictor on original generated offroad mirror, analytic clipped contacts; private MuJoCo steps only, no new Gazebo campaign.',
        primary='All46 holds start105.520..105.745s, end105.525..105.750s; no exclusions. Nonzero plant drift retained.',
        stop='Any integrity/adequacy/informativeness failure stops conditional gain design and live candidate. No gate tuning, model variants or retry to pass.',
        calibration='All fit residuals retained and reported; not a separate all-fits gate and never a sample exclusion.',
        scope='One-step necessary model gate, not full observer/reference closed-loop validation, gain-mismatch causality or stability proof. Actual feedback map separately reconstructed.',
        no_default_change=True,no_gain_candidate_selected=True,no_new_Gazebo_run=True)
    out.mkdir(parents=True)
    for name,h in sources.items():
        p=out/'source'/name;p.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(ROOT/name,p);assert binding(p)['sha256']==h
    (out/'registration.json').write_text(json.dumps(record,indent=2,sort_keys=True,allow_nan=False)+'\n')
    (out/'research_notes.diff').write_text(subprocess.check_output(['git','diff','--','ITERATION_LOG.md','docs/iterations/2026-11-28/README.md'],cwd=ROOT,text=True))
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),sha256=binding(out/'registration.json')['sha256'],sources=len(sources),inputs=len(inputs),predictions_started=False)))


if __name__=='__main__':main()
