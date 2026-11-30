"""Actual OS returncode receipt for I115 closed-video decode QA."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import os,subprocess
import common

def main():
    out=common.BASE/'publication/processes/qa';out.mkdir(parents=True,exist_ok=False)
    cmd=[str(common.ROOT/'.venv/bin/python'),'-B',str(common.HERE/'qa.py'),'--out',str(common.BASE/'publication/qa_stage01')]
    common.write_json(out/'registered_before_launch.json',{'utc':common.utc(),'command':cmd,'bindings':[common.digest(p) for p in [Path(__file__),common.HERE/'qa.py',common.HERE/'common.py']],'purpose':'Post-encode all-frame decode QA only; no physics'})
    env=dict(os.environ);env['PYTHONDONTWRITEBYTECODE']='1';env['OPENBLAS_NUM_THREADS']='1';env['OMP_NUM_THREADS']='1'
    with (out/'stdout.log').open('wb') as stdout,(out/'stderr.log').open('wb') as stderr:
        result=subprocess.run(cmd,cwd=common.ROOT,env=env,stdout=stdout,stderr=stderr)
    common.write_json(out/'observed_exit.json',{'utc':common.utc(),'actual_observed_exit_code':result.returncode,'pid':os.getpid(),'no_physics':True})
    print(result.returncode,flush=True);sys.exit(result.returncode)
if __name__=='__main__':main()
