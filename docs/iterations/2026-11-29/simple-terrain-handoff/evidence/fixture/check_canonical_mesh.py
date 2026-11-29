"""Prove mesh byte identity across analysis and actual Gazebo Python envs.

Only writes world/model files and hashes the sampled OBJ; no server or steps.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import platform
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    out=parser.parse_args().output.resolve();out.mkdir(parents=True,exist_ok=False)
    registration={str(p.relative_to(ROOT)):dict(bytes=p.stat().st_size,sha256=sha(p))
        for p in [Path(__file__),HERE/'terrain_route.py',HERE/'settings.json',HERE/'validation_stage01/report.json',
                  ROOT/'src/spherical_wheel/gazebo/worlds.py',ROOT/'config/model.yaml']}
    (out/'registered_before_geometry.json').write_text(json.dumps(registration,indent=2)+'\n')
    spec=importlib.util.spec_from_file_location('i109_canonical_mesh_fixture',HERE/'terrain_route.py')
    fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)
    from spherical_wheel.model import load_config
    from spherical_wheel.gazebo.worlds import write_world
    config=load_config();old=json.loads((HERE/'validation_stage01/report.json').read_text());results={};expected={}
    for name in fixture.FIXTURE_IDS:
        directory=out/'worlds'/name
        write_world(directory,config,ground='mesh',terrain=fixture.make_terrain(name),
            cell_m=fixture.SETTINGS['mesh_cell_m'],mesh_bounds=fixture.PHYSICAL_MESH_BOUNDS,
            name='i109_'+name,scene_broadcaster=False)
        info=json.loads((directory/'world_info.json').read_text());mesh=Path(info['mesh'])
        original=ROOT/old['fixtures'][name]['mesh'];same=mesh.read_bytes()==original.read_bytes()
        results[name]=dict(mesh_byte_exact=same,sha256=sha(mesh),bytes=mesh.stat().st_size,
            canonical_mesh=str(mesh.relative_to(ROOT)),analysis_mesh=str(original.relative_to(ROOT)))
        expected[name]=dict(sha256=sha(mesh),bytes=mesh.stat().st_size,bounds=info['bounds'],
            cell_m=info['cell_m'],vertices=info['vertices'],terrain=info['terrain'],ground='mesh')
    unchanged=all(sha(ROOT/name)==value['sha256'] for name,value in registration.items())
    report=dict(iteration='I-109',physical_episodes=0,python=platform.python_version(),numpy=np.__version__,
        fixtures=results,registered_inputs_unchanged=unchanged,
        passed=all(v['mesh_byte_exact'] for v in results.values()) and unchanged,
        scope='Static file generation only. Same analytic fixtures and exact physicalOBJbytes; no physics/contactsolve.')
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    (out/'mesh_expectations.json').write_text(json.dumps(expected,indent=2)+'\n')
    assert report['passed'];print(json.dumps(report,indent=2))


if __name__=='__main__':main()
