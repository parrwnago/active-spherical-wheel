"""Freeze I109 source, simple fixtures, criteria and the original gain bank."""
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
    spec = importlib.util.spec_from_file_location('_i109_register_runner', HERE/'run_case.py')
    r = importlib.util.module_from_spec(spec); sys.modules[spec.name] = r; spec.loader.exec_module(r)
    out = BASE/'protocol/frozen_stage01'; assert not out.exists()
    old_protocol = r.I108/'protocol/frozen_stage01/protocol.json'
    old = json.loads(old_protocol.read_text())
    sources = dict(old['source_sha256'])
    # Historical comparison arrays are not inputs to this new terrain study.
    inputs = {str(r.SEED_CACHE.relative_to(ROOT)): r.SEED_CACHE_SHA,
              str(old_protocol.relative_to(ROOT)): r.sha(old_protocol)}
    for name, digest in sources.items(): assert r.sha(ROOT/name)==digest, name
    for folder in ('fixture','feature','runner','evaluation','verification','publication'):
        for p in (BASE/folder).glob('*.py'): sources[str(p.relative_to(ROOT))]=r.sha(p)
        for p in (BASE/folder).glob('*.json'): inputs[str(p.relative_to(ROOT))]=r.sha(p)
        for pattern in ('registered_stage*/registration.json', 'frozen_stage*/receipt.json',
                        'frozen_stage*/registration_before_tests.json', 'contracts_stage*/receipt.json',
                        'contracts_stage*/registered_before_tests.json'):
            for p in (BASE/folder).glob(pattern): inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for p in [r.HELPER, ROOT/'gazebo/plugin/SphericalWheelBridge.cc', ROOT/'gazebo/physics/ExactPhysics.cc']:
        if p.exists(): sources[str(p.relative_to(ROOT))]=r.sha(p)
    for p in [ROOT/'build/gazebo/libAswExactPhysics.so',
              r.I108/'feature/frozen_stage01/registration_before_tests.json',
              r.I108/'feature/settings.json']:
        inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for folder in ('canonical_compile_stage01', 'canonical_mesh_stage01'):
        for p in (BASE/'fixture'/folder).glob('*.json'):
            inputs[str(p.relative_to(ROOT))]=r.sha(p)
    for folder in ('static_compile_stage01', 'static_compile_stage02', 'static_smoke_stage01'):
        for p in (BASE/'publication'/folder).glob('*.json'):
            inputs[str(p.relative_to(ROOT))]=r.sha(p)
    # Bind the loaded bridge binary as well as its source.
    from spherical_wheel.gazebo.bridge import plugin_path
    plugin = Path(plugin_path()); inputs[str(plugin.relative_to(ROOT))]=r.sha(plugin)
    settings = HERE/'settings.json'
    if settings.exists(): assert json.loads(settings.read_text())==r.SETTINGS
    else: r.write(settings,r.SETTINGS)
    inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
    fixture = r.fixture_module(); route = fixture.make_route()
    fixture_report_path = BASE/'fixture/validation_stage01/report.json'
    fixture_report = json.loads(fixture_report_path.read_text())
    if not fixture_report['passed'] or fixture_report['physical_episodes'] != 0:
        raise ValueError('Completed static-only fixture validation required before freezing')
    inputs[str(fixture_report_path.relative_to(ROOT))] = r.sha(fixture_report_path)
    validated_meshes = {}
    for name in ('flat','ramp','bank'):
        mesh = ROOT/fixture_report['fixtures'][name]['mesh']
        validated_meshes[name] = r.sha(mesh)
        inputs[str(mesh.relative_to(ROOT))] = validated_meshes[name]
    protocol = dict(iteration='I-109', utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256=sources,input_sha256=inputs,runner_settings=r.SETTINGS,
        route_spec=route.spec(),world_options=r.safe(fixture.world_options()),
        terrain_specs={name:fixture.make_terrain(name).spec() for name in ('flat','ramp','bank')},
        validated_mesh_sha256=validated_meshes,
        simulator='Gazebo Harmonic8.10.0, DART6.19.5 via gz-physics7.5.0, ODE collision',
        scope='Six new simple-terrain episodes: flat/ramp/bank × native N and exact I108 S0 law enabled from0. No old Mars all79 equality claim.',
        measurement_boundary='Exact body/encoder state and original momentum observer/inferred contact online; map and solver truth only for setup/evaluation.',
        validity='Same-fixture initial physical/observer/prior equality, native input routing, declared S0 output ledger and actual held-input verification. Physical setup errors differ from scientific falls.',
        completion='Full horizon, integrity and fixed12-check absolute acceptance remain separate. N/S0 differences are descriptive, with no new paired continuation gates; fixed final30.5–32.5s cannot be replaced by last2s of an early recording.',
        no_default_change=True,no_parameter_sweep=True,
        source_qualification='Immutable I108 helper/handoff sources are reused explicitly; new feature changes enable index to0 and metadata only. No terrain knowledge is supplied to live control.')
    out.mkdir(parents=True)
    for name, digest in sources.items():
        dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst)
        assert r.sha(dst)==digest
    r.write(out/'protocol.json',protocol)
    print(json.dumps(dict(protocol=str(out/'protocol.json'),sha256=r.sha(out/'protocol.json'),
        sources=len(sources),inputs=len(inputs),physics_started=False)))


if __name__=='__main__': main()
