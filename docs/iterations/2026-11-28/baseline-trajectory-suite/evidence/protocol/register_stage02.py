"""Register I91 fixed-baseline generalization and strict rotation-stop screen."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil,subprocess
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
OLD=ROOT/'results/current_belt_capacity_20261128'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def main():
    out=BASE/'protocol/frozen_stage02'
    if out.exists():raise FileExistsError(out)
    oldpath=OLD/'protocol/frozen_stage01/protocol.json';old=json.loads(oldpath.read_text())
    sources,inputs=dict(old['source_sha256']),dict(old['input_sha256'])
    for group in (sources,inputs):
        for name,h in group.items():assert sha(ROOT/name)==h,name
    own=sorted((BASE/'runner').glob('*.py'))+sorted((BASE/'protocol').glob('*.py'))+[OLD/'runner/run_case.py']
    for p in own:sources[str(p.relative_to(ROOT))]=sha(p)
    settingspath=BASE/'runner/settings.json';settings=json.loads(settingspath.read_text())
    defs=BASE/'evaluation/definitions.json'
    assert sha(defs)=='2a85a0bd7cc2d81e9571f45130c2a4c29e42fedd5709f8adcaff84d3d13e737b'
    definitions=json.loads(defs.read_text())
    baseline=OLD/'campaign/runs/B060/child/campaign/runs/eight_m100_N'
    extras=[settingspath,defs,oldpath,OLD/'campaign/outputs_sealed.json',baseline/'precision.npz',baseline/'rollout.npz']
    extras+=sorted((BASE/'runner').glob('contracts*/receipt.json'))
    extras+=sorted((BASE/'runner').glob('contracts*/registered_before_tests.json'))
    extras+=sorted((BASE/'evaluation/definitions_registered_stage01').glob('*.json'))
    extras += [BASE/'protocol/frozen_stage01/registration.json',BASE/'campaign/lead_console_recovery_stage02.json',BASE/'campaign/launch_completed.json']
    lead=BASE/'campaign/runs/eight_m100_N'
    extras += [lead/name for name in ['outcome.json','baseline_comparison.json','artifact_manifest.json','runner_failure.json']]
    extras += [lead/'child/campaign/runs/eight_m100_N'/name for name in ['precision.npz','rollout.npz']]
    for p in extras:inputs[str(p.relative_to(ROOT))]=sha(p)
    seal=json.loads((OLD/'campaign/outputs_sealed.json').read_text())
    for p in [baseline/'precision.npz',baseline/'rollout.npz']:assert sha(p)==seal['files'][str(p.relative_to(OLD))]['sha256']
    r=dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,runner_settings=settings,cases=settings['cases'],
        execution_order=[x['case_id'] for x in settings['cases']],lead_case_id=settings['lead_case_id'],
        definitions=definitions,gain_cache=old['gain_cache'],bridge_binary_sha256=old['bridge_binary_sha256'],exact_physics_binary_sha256=old['exact_physics_binary_sha256'],parameters=old['parameters'],
        question='How does the fixed best-tested native B060 baseline perform across the original three routes and three initial shaft phases?',
        user_requirement='Path following, balance, goal arrival AND rotation settling. Final2s full platform angular-speed norm<=0.05rad/s required; historic world-Z criterion separate. No prescribed heading angle.',
        conditions='Original I76 Mars map/site/routes: straight andarc moderate45s/yaw113deg; eight rough_stress133s/yaw158deg; phases-1,+.3,+.9rad; original10sgoalhold.',
        design_bounds=[1.5,.6,.6,.3,.3],operating_bounds=[1.5,.6,.6,.6,.6],
        measurement_boundary='Exact simulated bodyq/v and previousactualinput; observer/current knowngeometry supply live contacts. Solvedcontacts/terrain evaluation-only.',
        baseline_gate='Lead full133s all79fields byteexact oldI82B060, including terminalmask. Only identity/integrity gates subsequent launches, not performance.',
        execution='Nine serial isolated processes, one attempt each, allnonleadcases run regardlessperformance. Retain nonzeroexits/partial/failure outputs; no automatic policy retry.',
        evaluation_registration='Definitions frozen beforephysics; evaluation/verifier/media source will be separately frozen before reading new arrays. Unfinished downstream implementation not included in this physical source map.',
        no_controller_or_default_change=True,no_new_estimator=True,no_parameter_tuning=True,
        acceptance='Allnine requiredscreenpasses needed for PASS_FIXED_BASELINE_SCREEN. Known oldB060eight-1 residualrotation already exceedsstopband; failurehonestlyremainsvisible. Uservisualstoppingdecision separate.',
        known_prior='I82B060 improvesoneeightcase; it is not established as bestacrossroutes. I90stoppedmodel-informedgaindesign. Userrequestsbroaderfixed-baselineevidence now.')
    r['resume_qualification']='Originalleadactualexit1aftervaliddata/manifests due NumPybool finalconsoleJSON only. Recoveryreceiptbindsall79parity/540manifestmembers; noleadphysicsrerun. Remaining8 usefinalconsoleformatfix, controller/model/references/gatesunchanged.'
    r['lead_physics_registration']='results/baseline_trajectory_suite_20261128/protocol/frozen_stage01/registration.json'
    out.mkdir(parents=True)
    for name,h in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(ROOT/name,target);assert sha(target)==h
    (out/'registration.json').write_text(json.dumps(r,indent=2,sort_keys=True,allow_nan=False)+'\n')
    (out/'research_notes.diff').write_text(subprocess.check_output(['git','diff','--','ITERATION_LOG.md','docs/iterations/2026-11-28/README.md'],cwd=ROOT,text=True))
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),sha256=sha(out/'registration.json'),sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
