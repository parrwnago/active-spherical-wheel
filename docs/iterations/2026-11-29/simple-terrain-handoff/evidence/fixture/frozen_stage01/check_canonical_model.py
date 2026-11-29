"""Compile the already generated static mirrors in the actual Gazebo env only.

No Gazebo simulator is constructed; no mj_step or contact-force query is used.
"""
import argparse
import hashlib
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
    inputs=[Path(__file__),HERE/'validation_stage01/report.json']
    for name in ['flat','ramp','bank']:
        inputs+=sorted((HERE/'validation_stage01/mirror_models'/name).rglob('*'))
    binding={str(p.relative_to(ROOT)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in inputs if p.is_file()}
    (out/'registered_before_compile.json').write_text(json.dumps(binding,indent=2)+'\n')
    import mujoco
    checks={}
    for name in ['flat','ramp','bank']:
        model=mujoco.MjModel.from_xml_path(str(HERE/'validation_stage01/mirror_models'/name/'model_offroad.xml'))
        floor=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
        shell=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'shell_A_smooth')
        checks[name]=bool(model.geom_user[shell,4]==.12 and model.geom_friction[floor,0]==.7 and model.nq==10 and model.nv==9)
    unchanged=all(sha(ROOT/name)==value['sha256'] for name,value in binding.items())
    report=dict(iteration='I-109',scope='Existing generated model compilation in canonical Gazebo env. No dynamics/server/contact solve.',
        python=platform.python_version(),mujoco=mujoco.__version__,checks=checks,inputs_unchanged=unchanged,
        physical_episodes=0,passed=all(checks.values()) and unchanged)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    assert report['passed'];print(json.dumps(report,indent=2))


if __name__=='__main__':main()
