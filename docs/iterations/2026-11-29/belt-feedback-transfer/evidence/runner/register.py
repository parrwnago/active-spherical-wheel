"""Freeze I100 controller tools, comparator inputs and criteria before physics."""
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
    spec=importlib.util.spec_from_file_location('_i100_register_runner',HERE/'run_case.py');r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)
    out=BASE/'protocol/frozen_stage01';assert not out.exists()
    prior=json.loads(r.I91_REGISTRATION.read_text());sources=dict(prior['source_sha256']);inputs=dict(prior['input_sha256'])
    for group in [sources,inputs]:
        for name,expected in group.items():assert r.sha(ROOT/name)==expected,name
    additions=list(HERE.glob('*.py'))+[r.HELPER]
    for folder in ['feature','evaluation']:
        additions+=list((BASE/folder).glob('*.py'))
    for p in additions:sources[str(p.relative_to(ROOT))]=r.sha(p)
    settings=HERE/'settings.json'
    if not settings.exists():r.write(settings,r.SETTINGS)
    inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
    for p in [r.I91_REGISTRATION,r.I91/'campaign/outputs_sealed.json',BASE/'feature/settings.json',BASE/'feature/frozen_stage01/receipt.json',ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json']:
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    registrations=sorted((BASE/'evaluation').glob('registered_stage*/registration.json'))
    for p in registrations:inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for case in sorted({job['case_id'] for job in r.JOBS}):
        for name in ['precision.npz','rollout.npz','summary.json','provenance.json']:
            p=r.baseline_path(case).parent/name;inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for folder in ['feature','evaluation']:
        for p in (BASE/folder).glob('*.json'):inputs[str(p.relative_to(ROOT))]=r.sha(p)
    protocol=dict(iteration='I-100',utc=datetime.now(timezone.utc).isoformat(),source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        runner_settings=r.SETTINGS,source_sha256=sources,input_sha256=inputs,
        scope='Two full45s N/Z straight−1 cases; time-gated belt-B feedback ablation20.590–21.000s. No combined feature/default promotion.',
        criteria='Descriptive fixed preburst/active/event/followup/full/final windows plus unchanged strict I91 full45s screens. No deployable-policy or automatic adoption claim.',
        measurement_boundary='Current exact simulated state plus original momentum observer and geometry; solved contacts/terrain diagnostic-only.',
        validity='Z requires fresh N all79 full45s I91 proof; native references/gains/error/support plus declared belt-B feedback mask checked. Upstream burst retained unchanged. All source/input hashes fixed.',
        completion='Physical process completion, native validity, descriptive performance and ultimate full-route acceptance are distinct. Candidate fall/early stop is retained as an adverse scientific result.',
        source_qualification='Original core/defaults unchanged; result-owned belt-feedback ablation adapter is opt-in. Inherited candidate flag verifies native inputs plus declared extra, not absence of added command. Native component fields stay raw.',
        parameters_not_tuned_after_outcomes=True,no_default_change=True)
    out.mkdir(parents=True)
    for name,expected in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target);assert r.sha(target)==expected
    r.write(out/'protocol.json',protocol)
    print(json.dumps(dict(protocol=str((out/'protocol.json').relative_to(ROOT)),sha256=r.sha(out/'protocol.json'),sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
