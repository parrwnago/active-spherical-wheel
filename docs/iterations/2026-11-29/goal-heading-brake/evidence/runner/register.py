"""Freeze I104 controller tools, comparator inputs and criteria before physics."""
from pathlib import Path
from datetime import datetime,timezone
import importlib.util
import json
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent


def main():
    spec=importlib.util.spec_from_file_location('_i104_register_runner',HERE/'run_case.py');r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)
    out=BASE/'protocol/frozen_stage02';assert not out.exists()
    prior=json.loads(r.I91_REGISTRATION.read_text());sources=dict(prior['source_sha256']);inputs=dict(prior['input_sha256'])
    for group in [sources,inputs]:
        for name,expected in group.items():assert r.sha(ROOT/name)==expected,name
    additions=list(HERE.glob('*.py'))+[r.HELPER,r.HROOT/'feature/adapter.py',r.HROOT/'feature/normal_filter.py',ROOT/'results/gap_recovery_and_reference_20261128/gap/adapter.py',ROOT/'src/spherical_wheel/gap_recovery.py',ROOT/'src/spherical_wheel/tilt_reference.py']
    for folder in ['feature','evaluation']:
        additions+=list((BASE/folder).glob('*.py'))
    for p in additions:sources[str(p.relative_to(ROOT))]=r.sha(p)
    settings=HERE/'settings.json'
    if not settings.exists():r.write(settings,r.SETTINGS)
    inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
    for p in [r.I91_REGISTRATION,r.I91/'campaign/outputs_sealed.json',BASE/'feature/settings.json',BASE/'feature/frozen_stage01/receipt.json',ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json']:
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for p in [r.HROOT/'campaign/outputs_sealed.json',r.HROOT/'feature/settings.json',r.HROOT/'protocol/frozen_stage02/protocol.json',r.HROOT/'evaluation/completed_stage01/report.json',ROOT/'results/goal_balance_release_20261129/campaign/outputs_sealed.json',ROOT/'results/goal_balance_release_20261129/evaluation/completed_stage01/report.json']:
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for outer in [r.H_OUTER,r.N_OUTER,r.J_OUTER]:
        for p in [outer/'outcome.json',outer/'artifact_manifest.json',outer/'feature_rows.jsonl',outer/'child/campaign/runs/eight_p090_N/precision.npz',outer/'child/campaign/runs/eight_p090_N/summary.json']:
            inputs[str(p.relative_to(ROOT))]=r.sha(p)
    registrations=sorted((BASE/'evaluation').glob('registered_stage*/registration.json'))
    for p in registrations:inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for case in sorted({job['case_id'] for job in r.JOBS}):
        for name in ['precision.npz','rollout.npz','summary.json','provenance.json']:
            p=r.baseline_path(case).parent/name;inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for folder in ['feature','evaluation']:
        for p in (BASE/folder).glob('*.json'):inputs[str(p.relative_to(ROOT))]=r.sha(p)
    protocol=dict(iteration='I-104',utc=datetime.now(timezone.utc).isoformat(),source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        runner_settings=r.SETTINGS,source_sha256=sources,input_sha256=inputs,
        scope='One K133s goal heading-brake rollout; sealed I99 H/N reused, all79 early prefix proof. New capture122–133 has no matched H1ms capture.',
        criteria='Full133s USED-target and RAW-CURRENT-NATIVE I91 vectors with unchanged12 PERFORMANCE thresholds, fixed goal/brake-entry/final windows and actual rotation settling. Original native-only integrity reported unchanged; declared-goal-policy validity separate. Old I99 initial prefix failures preserved.',
        measurement_boundary='Current exact simulated state plus original momentum observer and geometry; solved contacts/terrain diagnostic-only.',
        validity='K requires sealed I99 H/N complete records; all79 byte-prefix proof and physical-state/observer prefix through first applied command, declared H consumers and goal heading stage exact.',
        completion='Physical process completion, native validity, descriptive performance and ultimate full-route acceptance are distinct. Candidate fall/early stop is retained as an adverse scientific result.',
        source_qualification='Original core/defaults and old I99 H source unchanged. K goal-brake wrapper leaves H filter intact, adds a truthful bounded goal heading stage. Original native free_heading is reported as actually observed (false when brake acts); declared policy validity separate. All remaining raw consumers unchanged; all actual command stages remain truthful.',
        parameters_not_tuned_after_outcomes=True,no_default_change=True)
    out.mkdir(parents=True)
    for name,expected in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target);assert r.sha(target)==expected
    r.write(out/'protocol.json',protocol)
    print(json.dumps(dict(protocol=str((out/'protocol.json').relative_to(ROOT)),sha256=r.sha(out/'protocol.json'),sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
