"""Freeze I111 before physical trajectories; bind immutable I109 evidence."""
from pathlib import Path
from datetime import datetime, timezone
import importlib.util
import json
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent


def main():
    spec = importlib.util.spec_from_file_location('_i111_register_runner', HERE/'run_case.py')
    r = importlib.util.module_from_spec(spec); sys.modules[spec.name] = r; spec.loader.exec_module(r)
    out = BASE/'protocol/frozen_stage01'; assert not out.exists()
    old_protocol = r.I109/'protocol/frozen_stage01/protocol.json'
    old = json.loads(old_protocol.read_text())
    sources = dict(old['source_sha256'])
    inputs = dict(old['input_sha256'])
    for group in (sources, inputs):
        for name, digest in group.items(): assert r.sha(ROOT/name)==digest, name
    inputs[str(old_protocol.relative_to(ROOT))]=r.sha(old_protocol)
    for relative in ('campaign/outputs_sealed.json','campaign/bank_N/precision.npz',
                     'campaign/bank_N/outcome.json','campaign/bank_N/runtime_before_physics.json',
                     'campaign/bank_N/ground_verification_before_episode.json'):
        p=r.I109/relative;inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for p in (BASE/'protocol').glob('*.json'):
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for folder in ('feature','runner','evaluation','verification','publication','preflight_smoke'):
        for p in (BASE/folder).glob('*.py'): sources[str(p.relative_to(ROOT))]=r.sha(p)
        for p in (BASE/folder).glob('*.json'): inputs[str(p.relative_to(ROOT))]=r.sha(p)
        for p in (BASE/folder).glob('*.md'): inputs[str(p.relative_to(ROOT))]=r.sha(p)
        for pattern in ('registered_stage*/*.json','frozen_stage*/*.json','contracts_stage*/*.json',
                        'static_*stage*/*.json','native_*stage*/*.json'):
            for p in (BASE/folder).glob(pattern):inputs[str(p.relative_to(ROOT))]=r.sha(p)
    smoke = BASE/'preflight_smoke'
    for p in (smoke/'completed_stage01').glob('*.json'):
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    smoke_registration = json.loads((smoke/'registered_stage01/registration.json').read_text())
    for name, item in smoke_registration['inputs'].items():
        assert r.sha(ROOT/name)==item['sha256'], name
        inputs[name]=item['sha256']
    for name, item in smoke_registration['source'].items():
        assert r.sha(ROOT/name)==item['sha256'], name
        sources[name]=item['sha256']
    for p in [r.HELPER, ROOT/'gazebo/plugin/SphericalWheelBridge.cc',ROOT/'gazebo/physics/ExactPhysics.cc']:
        if p.exists(): sources[str(p.relative_to(ROOT))]=r.sha(p)
    for p in [ROOT/'build/gazebo/libAswExactPhysics.so']:
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    from spherical_wheel.gazebo.bridge import plugin_path
    plugin=Path(plugin_path());inputs[str(plugin.relative_to(ROOT))]=r.sha(plugin)
    settings=HERE/'settings.json'
    if settings.exists():assert json.loads(settings.read_text())==r.SETTINGS
    else:r.write(settings,r.SETTINGS)
    inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
    fixture=r.fixture_module();route=fixture.make_route()
    protocol=dict(iteration='I-111',utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,runner_settings=r.SETTINGS,
        route_spec=route.spec(),world_options=r.safe(fixture.world_options()),
        terrain_specs={'bank':fixture.make_terrain('bank').spec()},
        validated_mesh_sha256={'bank':old['validated_mesh_sha256']['bank']},
        simulator=old['simulator'],
        scope='Three fresh32.5s bank trajectories: original native N, current-information coordination C, ideal-known-terrain contrast preview P. Same immutable I109 physical fixture/route/caps/gains.',
        measurement_boundary='N/C no online map. P declared feature may query separate ideal analytic map at nominal route t and t+.5s only. All use current native momentum observer/inferred contacts and exact body/encoder state. Physical contact truth never online.',
        validity='Fresh full N all50 byte-exact I109 bank parity. C/P same initial physical/observer/prior inputs. Current gain/holding/vertical rule unchanged; used references declared separately. C/P observed49 precision fields excluding declared map-access metadata must match before first nonzero P contrast, plus pre-actuation state there when both available. No activation/missing continuation is censored; shorter terminal held-mask exception explicit. Actual held inputs and next observer propagation verified.',
        completion='Full horizon, integrity, original12 absolute performance checks and paired continuation hypotheses remain separate. Fixed final30.5–32.5s cannot be replaced by last2s of an early run.',
        no_default_change=True,no_parameter_sweep=True,physical_job_order=['bank_N','bank_C','bank_P'],
        source_qualification='Immutable I109 setup/lifecycle/fixture with new reference-only C/P adapters. No post-feedback output intervention or native default change. All same-state raw native shadows are diagnostics, not independent native rollout.')
    out.mkdir(parents=True)
    for name,digest in sources.items():
        dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst)
        assert r.sha(dst)==digest
    r.write(out/'protocol.json',protocol)
    print(json.dumps(dict(protocol=str(out/'protocol.json'),sha256=r.sha(out/'protocol.json'),sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__':main()
