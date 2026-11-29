"""Close I90 predictions and all source/input bindings before endpoint scoring."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def main():
    out=BASE/'prediction/outputs_sealed.json'
    if out.exists():raise FileExistsError(out)
    reg=BASE/'protocol/frozen_stage01/registration.json';r=json.loads(reg.read_text())
    for name in ['source_sha256','input_sha256']:
        for path,h in r[name].items():assert binding(ROOT/path)['sha256']==h,path
    actual=json.loads((BASE/'protocol/prediction_observed_exit.json').read_text())
    assert actual['actual_observed_exit_code']==0
    results=BASE/'prediction/completed_stage01'
    outcome=json.loads((results/'outcome.json').read_text())
    assert outcome['all_anchors_attempted'] and outcome['anchors']==46 and outcome['source_and_inputs_unchanged']
    manifest=json.loads((results/'artifact_manifest.json').read_text())['files']
    for name,b in manifest.items():assert binding(results/name)==b,name
    files={str(p.relative_to(results)):binding(p) for p in sorted(results.rglob('*'))
        if p.is_file() and '__pycache__' not in p.parts}
    assert 'predictions.npz' in files and 'calibration.json' in files
    sealed=dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),relative_base=str(results.relative_to(ROOT)),
        files=files,registration_sha256=binding(reg)['sha256'],source_inputs_unchanged=True,
        registered_sources=len(r['source_sha256']),registered_inputs=len(r['input_sha256']),actual_observed_exit_code=0,
        execution_receipt_sha256=binding(BASE/'protocol/prediction_observed_exit.json')['sha256'],
        scope='Closed offline private plant predictions only; endpoint adequacy and conditional controller trial not yet evaluated.')
    out.write_text(json.dumps(sealed,indent=2,sort_keys=True,allow_nan=False)+'\n')
    print(json.dumps(dict(seal=str(out.relative_to(ROOT)),files=len(files),sha256=binding(out)['sha256'])))


if __name__=='__main__':main()
