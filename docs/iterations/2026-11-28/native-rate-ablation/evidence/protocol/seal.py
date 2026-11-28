"""Bind closed I87 physical pair outputs before downstream array analysis."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def binding(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())


def main():
    campaign=BASE/'campaign';out=campaign/'outputs_sealed.json'
    if out.exists():raise FileExistsError(out)
    registration=BASE/'protocol/frozen_stage01/registration.json';p=json.loads(registration.read_text())
    for group in ('source_sha256','input_sha256'):
        for name,expected in p[group].items():assert binding(ROOT/name)['sha256']==expected,name
    exits=json.loads((campaign/'launch_completed.json').read_text())['actual_observed_exits']
    assert exits=={'N':0,'R':0}
    for arm in ('N','R'):
        run=campaign/'runs'/arm
        outcome=json.loads((run/'outcome.json').read_text())
        assert outcome['post_run_integrity_passed'] and outcome['physical_horizon_reached']
        if arm=='N':assert outcome['baseline_all79_exact']
        manifest=json.loads((run/'artifact_manifest.json').read_text())['files']
        for name,record in manifest.items():assert binding(run/name)==record,name
    files={str(path.relative_to(BASE)):binding(path) for path in sorted(campaign.rglob('*'))
           if path.is_file() and '__pycache__' not in path.parts}
    result=dict(iteration='I-87',utc=datetime.now(timezone.utc).isoformat(),relative_base=str(BASE.relative_to(ROOT)),
        registration_sha256=binding(registration)['sha256'],actual_observed_exits=exits,
        registered_source_count=len(p['source_sha256']),registered_input_count=len(p['input_sha256']),
        source_inputs_unchanged=True,files=files,
        scope='Both full133s physical arms closed with integrity; completion is separate from acceptance. All campaign files exceptPythoncache bound.')
    with out.open('x') as f:json.dump(result,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
    print(json.dumps(dict(output_seal=str(out.relative_to(ROOT)),sha256=binding(out)['sha256'],files=len(files))))


if __name__=='__main__':main()
