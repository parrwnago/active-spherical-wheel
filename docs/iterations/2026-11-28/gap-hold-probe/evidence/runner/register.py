"""Register the fixed I94 two-arm probe before any physics."""
from pathlib import Path
from datetime import datetime, timezone
import importlib.util
import json
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent


def main():
    spec=importlib.util.spec_from_file_location('_i94_register_runner',HERE/'run_probe.py')
    r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)
    out=BASE/'protocol/frozen_stage01';assert not out.exists()
    prior=json.loads(r.I91_REGISTRATION.read_text())
    sources=dict(prior['source_sha256']);inputs=dict(prior['input_sha256'])
    for group in [sources,inputs]:
        for name,expected in group.items():assert r.sha(ROOT/name)==expected,name
    for path in sorted(HERE.glob('*.py'))+[r.HELPER]:sources[str(path.relative_to(ROOT))]=r.sha(path)
    settings=HERE/'settings.json'
    if not settings.exists():r.write(settings,r.SETTINGS)
    inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
    for path in [r.I91_REGISTRATION,r.I91/'campaign/outputs_sealed.json',r.BASELINE,
                 r.BASELINE.parent/'rollout.npz',r.BASELINE.parent/'summary.json',r.BASELINE.parent/'provenance.json']:
        inputs[str(path.relative_to(ROOT))]=r.sha(path)
    protocol=dict(iteration='I-94',registered_before_physics_utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        question='Does suppressing only requested-motion axial rimnormalhold in[25,40)s shorten the observed two-rim stall without a sharper localdeparture or balance loss?',
        runner_settings=r.SETTINGS,source_sha256=sources,input_sha256=inputs,
        baseline='Sealed I91eight_p090_N B060originalnative',
        source_protocol=str(r.I91_REGISTRATION.relative_to(ROOT)),source_protocol_sha256=r.sha(r.I91_REGISTRATION),
        intervention='Result-owned estimator.update wrapper changes onlyhold_axis; native rimfilter.2,gains,observer,locator,reference,caps,preview remain.',
        native_gate='All79sealedI91prefix45s exact except terminal unheldmask before candidate is allowed.',
        measurement_boundary='No contacts/terrain added tocontrol. Physical1mstraces diagnosticonly.',
        route='Original133seight kept; physicsstop45s. No reference retime or goal/fullrouteclaim.',
        no_default_change=True,parameters_not_tuned=True,
        limitations=['Holdfilter output feeds lean,staticfeedforward and previewplane; this is not a lean-only ablation.',
                     'Suppressing antitiphold could create unwanted loadshift/positivefeedback, so all localmotionandbalance regressions must remain.',
                     'A result from one time-scoped phase does not establish a general escapecontroller.'])
    out.mkdir(parents=True)
    for name,expected in sources.items():
        target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
        assert r.sha(target)==expected
    r.write(out/'protocol.json',protocol)
    print(json.dumps(dict(protocol=str((out/'protocol.json').relative_to(ROOT)),sha256=r.sha(out/'protocol.json'),
        sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
