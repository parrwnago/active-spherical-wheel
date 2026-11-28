"""Freeze one I88 N/S comparison of a slew-limited added angular reference."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
OLD=ROOT/'results/current_belt_capacity_20261128'


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def main():
    out=BASE/'protocol/frozen_stage01'
    if out.exists():raise FileExistsError(out)
    old_path=OLD/'protocol/frozen_stage01/protocol.json'
    old=json.loads(old_path.read_text())
    sources,inputs=dict(old['source_sha256']),dict(old['input_sha256'])
    for group in (sources,inputs):
        for name,expected in group.items():assert sha(ROOT/name)==expected,name
    for folder in ('runner','evaluation'):
        paths=sorted((BASE/folder).glob('*.py'))
        assert paths,'Component source missing: '+folder
        for p in paths:sources[str(p.relative_to(ROOT))]=sha(p)
        for p in sorted((BASE/folder).glob('*.json')):inputs[str(p.relative_to(ROOT))]=sha(p)
        for p in sorted((BASE/folder).glob('contracts*/receipt.json')):inputs[str(p.relative_to(ROOT))]=sha(p)
    evaluator_receipt=BASE/'evaluation/registered_stage01/registration.json'
    receipt=json.loads(evaluator_receipt.read_text())
    for name,expected in receipt['source_sha256'].items():
        assert sha(ROOT/name)==expected,name
        sources[name]=expected
    for name,expected in receipt.get('input_sha256',{}).items():
        assert sha(ROOT/name)==expected,name
        inputs[name]=expected
    inputs[str(evaluator_receipt.relative_to(ROOT))]=sha(evaluator_receipt)
    own=[Path(__file__).resolve(),BASE/'protocol/launch.py',BASE/'protocol/seal.py',
         OLD/'runner/run_case.py',
         ROOT/'results/recovery_assessment_20261128/evaluation/core.py',
         ROOT/'results/native_rate_ablation_20261128/runner/run_case.py',
         ROOT/'results/native_rate_ablation_20261128/runner/rate_policy.py',
         ROOT/'results/native_rate_ablation_20261128/evaluation/evaluate.py']
    for p in own:sources[str(p.relative_to(ROOT))]=sha(p)
    baseline=OLD/'campaign/runs/B060/child/campaign/runs/eight_m100_N'
    extras=[old_path,OLD/'campaign/outputs_sealed.json',baseline/'precision.npz',baseline/'rollout.npz',
        OLD/'campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror/model.xml',
        ROOT/'results/recovery_assessment_20261128/protocol/definitions.json',
        ROOT/'results/native_rate_ablation_20261128/runner/settings.json',
        ROOT/'results/native_rate_ablation_20261128/evaluation/definitions.json',
        ROOT/'results/native_rate_ablation_20261128/evaluation/completed_stage01/report.json',
        ROOT/'results/native_rate_ablation_20261128/evaluation/completed_stage01/R_signals.npz',
        ROOT/'results/native_rate_ablation_20261128/evaluation/completed_stage01/artifact_manifest.json',
        ROOT/'results/native_rate_ablation_20261128/evaluation/terminal_completed_stage01/report.json',
        ROOT/'results/native_rate_ablation_20261128/campaign/outputs_sealed.json',
        ROOT/'results/native_rate_ablation_20261128/campaign/runs/R/native/child/campaign/runs/eight_m100_N/precision.npz',
        ROOT/'results/native_rate_ablation_20261128/campaign/runs/R/policy.npz']
    for p in extras:inputs[str(p.relative_to(ROOT))]=sha(p)
    seal=json.loads((OLD/'campaign/outputs_sealed.json').read_text())
    for name in ('precision.npz','rollout.npz'):
        p=baseline/name
        assert sha(p)==seal['files'][str(p.relative_to(OLD))]['sha256']
    settings=json.loads((BASE/'runner/settings.json').read_text())
    definitions=json.loads((BASE/'evaluation/definitions.json').read_text())
    runtime_settings=sorted((BASE/'runner').glob('*settings.json'))
    policy={p.name:json.loads(p.read_text()) for p in runtime_settings}
    protocol=dict(iteration='I-88',utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,runner_settings=settings,
        policy_settings=policy,definitions=definitions,
        original_i82_protocol_sha256=sha(old_path),original_i82_output_seal_sha256=sha(OLD/'campaign/outputs_sealed.json'),
        scope='One prospective N/S full133s native B060 pair; old I82/I87 outcomes known. Historical I87R is context, not a fresh third arm. No new outcomes before registration.',
        candidate='Native desired-angle rule unchanged. Retain I87 causal desired-up rawrate60deg/s and105.4–106.3s quintic target. Project into previous-world-rate slewball150deg/s2 and remaining-time originball for exactzeroend. Sampled world-reference bound only; no physical acceleration claim. Native dropout cache restored.',
        design_bounds=[1.5,.6,.6,.3,.3],operating_bounds=[1.5,.6,.6,.6,.6],
        execution_order=['N','S'],baseline_gate='Fresh N all79/full26601 byte-exact old B060 before R launch.',
        measurement_boundary='Live input is exact simulated body state, actual previous command, momentum observer/current inferred support and known geometry. No physical contact/terrain truth or camera in policy. Carried rate may have a component about changing desiredup; no actual-yaw differentiation or heading helper.',
        analysis_registration='Independent verification and rendering may register separately before any new array reads.',
        decision='One fixed candidate. Strict primary sustained recovery plus all preregistered gates; secondary local benefit cannot substitute. No outcome tuning/retry or default promotion.',
        no_controller_default_change=True,no_new_estimator=True,no_parameter_search=True,
        gain_cache=old['gain_cache'],bridge_binary_sha256=old['bridge_binary_sha256'],
        exact_physics_binary_sha256=old['exact_physics_binary_sha256'],parameters=old['parameters'])
    out.mkdir(parents=True)
    for name,h in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,target);assert sha(target)==h
    p=out/'registration.json';p.write_text(json.dumps(protocol,indent=2,sort_keys=True,allow_nan=False)+'\n')
    print(json.dumps(dict(registration=str(p.relative_to(ROOT)),sha256=sha(p),sources=len(sources),inputs=len(inputs),new_physics_started=False)))


if __name__=='__main__':main()
