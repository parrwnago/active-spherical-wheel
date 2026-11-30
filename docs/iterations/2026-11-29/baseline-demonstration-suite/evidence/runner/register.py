"""Freeze I113 only after fixed fixture/consumer/runner review; no physics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,shutil,subprocess,sys
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=BASE/'protocol/frozen_stage01');a=p.parse_args()
 s=importlib.util.spec_from_file_location('_i113_register_runner',HERE/'run_case.py');r=importlib.util.module_from_spec(s);sys.modules[s.name]=r;s.loader.exec_module(r)
 out=a.output.resolve();assert not out.exists()
 oldpath=r.I109/'protocol/frozen_stage01/protocol.json';old=json.loads(oldpath.read_text());sources=dict(old['source_sha256']);inputs=dict(old['input_sha256'])
 for group in (sources,inputs):
  for name,digest in group.items():assert r.sha(ROOT/name)==digest,name
 for x in (oldpath,r.I109/'campaign/outputs_sealed.json',r.I109/'campaign/flat_N/precision.npz',r.I109/'campaign/flat_N/outcome.json'):
  inputs[str(x.relative_to(ROOT))]=r.sha(x)
 for folder in ('fixture','runner','evaluation','verification','publication'):
  directory=BASE/folder
  for x in directory.glob('*.py'):sources[str(x.relative_to(ROOT))]=r.sha(x)
  for x in directory.glob('*.md'):inputs[str(x.relative_to(ROOT))]=r.sha(x)
  for x in directory.glob('*.json'):inputs[str(x.relative_to(ROOT))]=r.sha(x)
  for pattern in ('*registered_stage*/*.json','frozen_stage*/*.json','contracts_stage*/*.json','validation_stage*/*.json','static_*stage*/*.json','root_*stage*/*.json'):
   for x in directory.glob(pattern):inputs[str(x.relative_to(ROOT))]=r.sha(x)
 for x in (BASE/'protocol').glob('*.json'):inputs[str(x.relative_to(ROOT))]=r.sha(x)
 # Bring externally stored fixture assets referenced by before-run registrations
 # into the full binding, preserving the original expected hashes.
 for x in (BASE/'fixture').rglob('*.json'):
  if 'source' in x.parts:continue
  d=json.loads(x.read_text())
  if not isinstance(d,dict):continue
  for key in ('inputs','input_sha256','source_assets'):
   items=d.get(key,{})
   if not isinstance(items,dict):continue
   for name,item in items.items():
    target=ROOT/name
    if not target.is_file():continue
    expected=item.get('sha256') if isinstance(item,dict) else item if isinstance(item,str) else None
    if expected is not None:assert r.sha(target)==expected,name;inputs[name]=expected
 for x in [r.HELPER,ROOT/'gazebo/plugin/SphericalWheelBridge.cc']:
  if x.exists():sources[str(x.relative_to(ROOT))]=r.sha(x)
 from spherical_wheel.gazebo.bridge import plugin_path
 for x in [ROOT/'build/gazebo/libAswExactPhysics.so',Path(plugin_path())]:inputs[str(x.relative_to(ROOT))]=r.sha(x)
 settings=HERE/'settings.json'
 if settings.exists():assert json.loads(settings.read_text())==r.SETTINGS
 else:r.write(settings,r.SETTINGS)
 inputs[str(settings.relative_to(ROOT))]=r.sha(settings)
 fixture=r.fixture_module();route_specs={job['job_id']:fixture.make_route(job['route_id'],job['terrain_id']).spec() for job in r.JOBS}
 protocol=dict(iteration='I-113',utc=datetime.now(timezone.utc).isoformat(),source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),source_sha256=sources,input_sha256=inputs,runner_settings=r.SETTINGS,route_specs=route_specs,terrain_specs={name:fixture.make_terrain(name).spec() for name in ('flat','bank','mars')},world_options={name:r.safe(fixture.world_options(name)) for name in ('flat','bank','mars')},site_specs={name:r.safe(fixture.site_spec(name)) for name in ('flat','bank','mars')},scope='Nine new fixed native baseline demonstrations; no candidate/model/controller/default change. Matched local curves, distinct global Mars site/frame. Lead all50 I109flat parity only.',simulator='Gazebo Harmonic8.10.0 /DART6.19.5/gz-physics7.5.0/ODEcollision;1ms physics/5ms commands.',information_boundary=r.SETTINGS['information'],logging=r.SETTINGS['logging'],classification='Historical route terrain screens remain separately labeled; accepted Mars eight roughstress and bank off-center fullslope can exceed nominal6deg crossslope. No screen is relabeled as pass.',completion='Recording integrity, physical completion and fixed absolute application acceptance are separate. Scientific failures retained; no automatic retry/outcome tuning.',execution='One detached child at a time. Coordinator resume attaches live wrapper or skips valid closed jobs; unknown/nonzero/integrity failure stops. Lead full/all50 pass before remaining8.',no_controller_or_default_change=True)
 out.mkdir(parents=True)
 for name,digest in sources.items():
  dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst);assert r.sha(dst)==digest
 r.write(out/'protocol.json',protocol);print(json.dumps(dict(protocol=str(out/'protocol.json'),sha256=r.sha(out/'protocol.json'),sources=len(sources),inputs=len(inputs),new_physics=False)))
if __name__=='__main__':main()
