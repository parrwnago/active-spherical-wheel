"""Close I91 attempts before scientific scoring; completion is separate."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def binding(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def main():
    campaign=BASE/'campaign';out=campaign/'outputs_sealed.json'
    if out.exists():raise FileExistsError(out)
    reg=BASE/'protocol/frozen_stage02/registration.json';r=json.loads(reg.read_text())
    for group in ('source_sha256','input_sha256'):
        for name,h in r[group].items():assert binding(ROOT/name)['sha256']==h,name
    launch=json.loads((campaign/'resume_completed_stage02.json').read_text());exits=launch['actual_observed_exits'];outcomes={}
    for case in r['execution_order']:
        run=campaign/'runs'/case
        if (run/'artifact_manifest.json').exists():
            for name,b in json.loads((run/'artifact_manifest.json').read_text())['files'].items():assert binding(run/name)==b,name
        outcomes[case]=json.loads((run/'outcome.json').read_text()) if (run/'outcome.json').exists() else None
    files={str(p.relative_to(BASE)):binding(p) for p in sorted(campaign.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}
    record=dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),relative_base=str(BASE.relative_to(ROOT)),files=files,
        registration_sha256=binding(reg)['sha256'],source_inputs_unchanged=True,actual_observed_exits=exits,planned_cases=9,attempted_cases=len(exits),
        all_processes_successful=len(exits)==9 and not any(exits.values()),outcomes=outcomes,
        lead_actual_exit1_retained=True,lead_post_record_console_error_recovered=True,
        lead_source_registration_sha256=binding(BASE/'protocol/frozen_stage01/registration.json')['sha256'],
        scientific_records_all_integrity_passed=all(x is not None and x.get('post_run_integrity_passed') for x in outcomes.values()),
        scope='All closed attempts retained, includingphysical/infrastructurefailures. Executioncompletion and scientificacceptability separate; no performance-basedcaseomission.')
    out.write_text(json.dumps(record,indent=2,sort_keys=True,allow_nan=False)+'\n')
    print(json.dumps(dict(output_seal=str(out.relative_to(ROOT)),files=len(files),sha256=binding(out)['sha256'],attempts=len(exits))))


if __name__=='__main__':main()
