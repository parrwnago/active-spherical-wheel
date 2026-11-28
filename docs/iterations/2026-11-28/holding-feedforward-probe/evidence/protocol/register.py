"""Freeze one I89 matched-prefix holding-feedforward causal diagnostic."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
OLD=ROOT/'results/current_belt_capacity_20261128'
I86=ROOT/'results/baseline_recovery_trace_20261128'


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
    return h.hexdigest()


def main():
    out=BASE/'protocol/frozen_stage01'
    if out.exists():raise FileExistsError(out)
    old_path=OLD/'protocol/frozen_stage01/protocol.json'
    old=json.loads(old_path.read_text())
    sources,inputs=dict(old['source_sha256']),dict(old['input_sha256'])
    for group in (sources,inputs):
        for name,h in group.items():assert sha(ROOT/name)==h,name
    for folder in ('runner','analysis'):
        paths=sorted((BASE/folder).glob('*.py'));assert paths,'Missing component '+folder
        for p in paths:sources[str(p.relative_to(ROOT))]=sha(p)
        for p in sorted((BASE/folder).glob('*.json')):inputs[str(p.relative_to(ROOT))]=sha(p)
        for p in sorted((BASE/folder).glob('contracts*/receipt.json')):inputs[str(p.relative_to(ROOT))]=sha(p)
    receipt_path=BASE/'analysis/registered_stage01/registration.json'
    receipt=json.loads(receipt_path.read_text())
    for key,target in [('source_sha256',sources),('input_sha256',inputs)]:
        for name,h in receipt.get(key,{}).items():assert sha(ROOT/name)==h,name;target[name]=h
    own=[Path(__file__).resolve(),BASE/'protocol/launch.py',BASE/'protocol/seal.py',
        OLD/'runner/run_case.py',I86/'runner/run_trace.py',
        ROOT/'results/slope_response_trace_20261128/runner/run_trace.py',
        ROOT/'results/causal_replay_20261126/substep_trace.py',
        ROOT/'results/slope_response_trace_20261128/analysis/core.py',
        ROOT/'results/baseline_recovery_trace_20261128/analysis/core.py',
        ROOT/'results/recovery_assessment_20261128/evaluation/core.py']
    for p in own:sources[str(p.relative_to(ROOT))]=sha(p)
    baseline=OLD/'campaign/runs/B060/child/campaign/runs/eight_m100_N'
    extras=[receipt_path,old_path,OLD/'campaign/outputs_sealed.json',baseline/'precision.npz',baseline/'rollout.npz',
        OLD/'campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror/model.xml',
        I86/'campaign/outputs_sealed.json',I86/'campaign/native106p5_stage01/substeps.npz',
        I86/'campaign/native106p5_stage01/capture_receipt.json',
        I86/'analysis/completed_stage01/report.json',
        ROOT/'results/recovery_assessment_20261128/protocol/definitions.json']
    for p in extras:inputs[str(p.relative_to(ROOT))]=sha(p)
    seal=json.loads((OLD/'campaign/outputs_sealed.json').read_text())
    for p in [baseline/'precision.npz',baseline/'rollout.npz']:
        assert sha(p)==seal['files'][str(p.relative_to(OLD))]['sha256']
    i86seal=json.loads((I86/'campaign/outputs_sealed.json').read_text())
    trace=I86/'campaign/native106p5_stage01/substeps.npz'
    assert sha(trace)==i86seal['files'][str(trace.relative_to(I86))]['sha256']
    settings=json.loads((BASE/'runner/settings.json').read_text())
    definitions=json.loads((BASE/'analysis/definitions.json').read_text())
    reg=dict(iteration='I-89',utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,runner_settings=settings,definitions=definitions,
        original_i82_protocol_sha256=sha(old_path),original_i82_output_seal_sha256=sha(OLD/'campaign/outputs_sealed.json'),
        scope='One fresh N/H106.5s diagnostic prefix pair; nominal path133s, not full-route acceptance or a proposed permanent hold.',
        question='Measure the changing nonzero holding-feedforward branch contribution after the initial common contact kick.',
        intervention='Cache first native support_torque vector at105.535s, hold only that output until105.635s exclusive, native again onrelease. Firstactivecall identical; normal/nativeangle/LQR/gains/observer/rolling/preparation remain live.',
        primary_endpoint='State at105.635s BEFORE release command acts; compare active100ms and initialmatchedholds. Release/tail effects separate.',
        design_bounds=[1.5,.6,.6,.3,.3],operating_bounds=[1.5,.6,.6,.6,.6],
        baseline_gate='FreshNall79prefix21301 exactI82B060 except finalunheldmask; native1msraw matchesI86 arrays.',
        execution_order=['N','H'],measurement_boundary='Exactsimbodyq/v, actualpreviouscommand, momentumobserver/currentknowngeometry only. Physicalcontacts/terrain offline evaluation.',
        guard_scope='Result-owned oldparent feedback guard retains gain/rawangle/XY checks and validates intended holding output without a secondlive support_torque call. Original file unchanged.',
        interpretation='Changes identify a short-window contribution, not proof of incorrect holding formula or a validated controller cure. Speed reduction with worse balance is not a fix. Null short-window effects do not exonerate later updates.',
        no_outcome_tuning_or_retry=True,no_controller_default_change=True,no_full_repo_suite_claim=True,
        gain_cache=old['gain_cache'],bridge_binary_sha256=old['bridge_binary_sha256'],
        exact_physics_binary_sha256=old['exact_physics_binary_sha256'],parameters=old['parameters'])
    out.mkdir(parents=True)
    for name,h in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,target);assert sha(target)==h
    p=out/'registration.json';p.write_text(json.dumps(reg,indent=2,sort_keys=True,allow_nan=False)+'\n')
    print(json.dumps(dict(registration=str(p.relative_to(ROOT)),sha256=sha(p),sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
