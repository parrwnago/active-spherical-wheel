"""Durable media-process receipts; no simulation launch capability."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import argparse,os,subprocess,json
import common

def main(a):
    a.receipts.mkdir(parents=True,exist_ok=False)
    cmd=[str(common.ROOT/'build/tools/bin/micromamba'),'run','-p',str(common.ROOT/'build/gazebo-env'),'python','-B',str(common.HERE/'render.py'),'encode','--product',a.product,'--out',str(a.out),'--root-go',str(a.root_go)]
    env=dict(os.environ)
    for k in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):env.pop(k,None)
    env.update(PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MUJOCO_GL='egl')
    bindings=[Path(__file__),common.HERE/'common.py',common.HERE/'render.py',common.HERE/'underbody.py',common.HERE/'config.json',common.HERE/'registered_stage04/registration.json',a.root_go]
    common.write_json(a.receipts/'registered_before_launch.json',{'utc':common.utc(),'purpose':'Later media-only process receipts; no I114 source changes','bindings':[common.digest(p) for p in bindings],'command':cmd,'cwd':str(common.ROOT),'no_physics':True})
    common.write_json(a.receipts/'start.json',{'utc':common.utc(),'pid':os.getpid(),'product':a.product})
    with (a.receipts/'stdout.log').open('wb') as stdout,(a.receipts/'stderr.log').open('wb') as stderr:
        result=subprocess.run(cmd,cwd=common.ROOT,env=env,stdout=stdout,stderr=stderr)
    common.write_json(a.receipts/'observed_exit.json',{'utc':common.utc(),'actual_observed_exit_code':result.returncode,'pid':os.getpid(),'product':a.product,'no_physics':True})
    print(json.dumps({'product':a.product,'actual_observed_exit_code':result.returncode,'receipts':str(a.receipts)}),flush=True)
    sys.exit(result.returncode)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--product',choices=['full','normal_diagnostic'],required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--root-go',type=Path,required=True);p.add_argument('--receipts',type=Path,required=True);main(p.parse_args())
