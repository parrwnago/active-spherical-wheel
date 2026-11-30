"""Freeze I114 only after route, native runner and consumers close; no physics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,shutil,subprocess,sys
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I113=ROOT/'results/baseline_demonstration_suite_20261129'

def include_declaration(registration,key,name,item,sources,inputs,historical,sha):
 target=(ROOT/name).resolve()
 if not target.is_file():return
 digest=item.get('sha256') if isinstance(item,dict) else item if isinstance(item,str) else None
 if digest is None:return
 name=str(target.relative_to(ROOT))
 if sha(target)==digest:
  (sources if key in ('sources','source_sha256') else inputs)[name]=digest
 else:
  # Rejected static candidates retain declarations against original filenames.
  # Exact preserved bytes are historical INPUTS, not final executed source.
  if not target.is_relative_to(BASE):raise AssertionError('External registered dependency changed: '+name)
  preferred=registration.parent/'source'/name
  candidates=[preferred] if preferred.is_file() and sha(preferred)==digest else []
  if not candidates:
   # A superseded planning stage can preserve registered INPUT metadata in a
   # separate source archive rather than beside its initial registration.
   suffix='/source/'+name
   candidates=[p for p in sorted(BASE.rglob(target.name)) if p.is_file() and str(p.relative_to(BASE)).endswith(suffix) and sha(p)==digest]
  if not candidates:raise AssertionError('Historical changed binding lacks exact preserved source: '+name)
  snapshot=candidates[0];snapshot_name=str(snapshot.relative_to(ROOT));inputs[snapshot_name]=digest
  historical.append(dict(registration=str(registration.relative_to(ROOT)),original_path=name,registered_sha256=digest,preserved_input=snapshot_name,classification='Earlier static/tested candidate source; not final executable source.'))

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,default=BASE/'protocol/frozen_stage01');a=ap.parse_args()
 spec=importlib.util.spec_from_file_location('_i114_register_runner',HERE/'run_case.py');runner=importlib.util.module_from_spec(spec);sys.modules[spec.name]=runner;spec.loader.exec_module(runner)
 out=a.output.resolve()
 if out.exists():raise FileExistsError('Frozen protocol immutable; choose a new stage')
 oldpath=I113/'protocol/frozen_stage01/protocol.json';old=json.loads(oldpath.read_text());sources=dict(old['source_sha256']);inputs=dict(old['input_sha256']);historical=[]
 for group in (sources,inputs):
  for name,digest in group.items():assert runner.sha(ROOT/name)==digest,name
 for path in [oldpath,I113/'campaign/outputs_sealed.json',I113/'campaign/mars_straight_N/precision.npz',I113/'campaign/mars_straight_N/outcome.json']:
  inputs[str(path.relative_to(ROOT))]=runner.sha(path)
 for folder in ('fixture','runner','evaluation','verification','publication','analysis'):
  directory=BASE/folder
  if not directory.exists():continue
  for path in directory.glob('*.py'):sources[str(path.relative_to(ROOT))]=runner.sha(path)
  for pattern in ('*.json','*.md','*registered_stage*/*.json','frozen_stage*/*.json','contracts_stage*/*.json','validation_stage*/*.json','static_*stage*/*.json','root_*stage*/*.json'):
   for path in directory.glob(pattern):inputs[str(path.relative_to(ROOT))]=runner.sha(path)
 # Source/asset declarations in fixed fixture and consumer registrations carry
 # dependencies not directly imported by the physical runner.
 for path in BASE.rglob('*.json'):
  if 'source' in path.relative_to(BASE).parts or path.is_relative_to(out):continue
  value=json.loads(path.read_text())
  if not isinstance(value,dict):continue
  for key,table in value.items():
   if key not in ('sources','source_sha256','source_assets','inputs','input_sha256','source_inputs') or not isinstance(table,dict):continue
   for name,item in table.items():
    include_declaration(path,key,name,item,sources,inputs,historical,runner.sha)
 for path in (BASE/'protocol').glob('*.json'):inputs[str(path.relative_to(ROOT))]=runner.sha(path)
 from spherical_wheel.gazebo.bridge import plugin_path
 for path in [ROOT/'build/gazebo/libAswExactPhysics.so',Path(plugin_path())]:inputs[str(path.relative_to(ROOT))]=runner.sha(path)
 assert json.loads((HERE/'settings.json').read_text())==runner.SETTINGS
 fixture=runner.fixture_module();terrains=sorted({j['terrain_id'] for j in runner.JOBS})
 protocol=dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),source_sha256=sources,input_sha256=inputs,runner_settings=runner.SETTINGS,route_specs={j['job_id']:fixture.make_route(j['route_id'],j['terrain_id']).spec() for j in runner.JOBS},terrain_specs={name:fixture.make_terrain(name).spec() for name in terrains},world_options={name:runner.safe(fixture.world_options(name)) for name in terrains},site_specs={name:runner.safe(fixture.site_spec(name)) for name in terrains},historical_source_bindings=historical,scope='One longer native-baseline Mars demonstration on a geometry-selected fixed route. No controller, gain, observer, heading-policy or default change; no performance-driven route selection.',simulator='Gazebo Harmonic8.10.0 /DART6.19.5/gz-physics7.5.0/ODEcollision;1ms physics/5ms commands.',information_boundary=runner.SETTINGS['information'],logging=runner.SETTINGS['logging'],classification='Static route terrain-feature and roughness review remains separate from recording, completion and the unchanged absolute application criteria; no claim every possible terrain type is crossed.',completion='Retain full or early scientifically failed attempt without retry/tuning. Nonzero, unobserved exit or integrity error stops before separately recorded correction.',execution='One durable detached physical child; attach live wrapper or skip valid closed result. No new physical parity lead; unchanged native command/held-step AST contracts and old Mars software/reference checks precede physics.',no_controller_or_default_change=True)
 out.mkdir(parents=True)
 for name,digest in sources.items():
  target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target);assert runner.sha(target)==digest
 runner.write(out/'protocol.json',protocol)
 print(json.dumps(dict(protocol=str(out/'protocol.json'),sha256=runner.sha(out/'protocol.json'),sources=len(sources),inputs=len(inputs),new_physics=False)))
if __name__=='__main__':main()
