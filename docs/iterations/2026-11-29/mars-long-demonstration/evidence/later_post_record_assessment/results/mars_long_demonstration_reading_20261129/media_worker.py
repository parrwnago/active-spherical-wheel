"""Later durable render orchestration; calls unchanged frozen renderer, never physics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,os,subprocess,sys
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'results/mars_long_demonstration_20261129'
HERE=Path(__file__).resolve().parent

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True);f.write('\n')
def worker(a):
    directory=HERE/'media_processes'/a.queue
    environment=os.environ.copy()
    for key in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:environment.pop(key,None)
    environment['OPENBLAS_NUM_THREADS']='1';environment['OMP_NUM_THREADS']='1'
    for product in a.products:
        job=directory/product;job.mkdir(exist_ok=False)
        command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(BASE/'publication/render.py'),'--case',str(BASE/'campaign/mars_long_N'),'--report',str(BASE/'evaluation/completed_stage01/report.json'),'--product',product,'--output',str(BASE/'publication'/f'{product}_stage01')]
        save(job/'registered_before_command.json',dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),command=command,worker_source=bind(Path(__file__)),frozen_renderer=bind(BASE/'publication/render.py'),scope='Later durable orchestration of frozenrecorded-pose renderer. No simulator, physicsretry, metric/gate/source changes. Nonzeroexit stops queue; no automaticrenderretry.'))
        with (job/'stdout.log').open('xb') as stream:
            child=subprocess.Popen(command,cwd=ROOT,env=environment,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
            save(job/'child_started.json',dict(pid=child.pid,command=command))
            code=child.wait()
        save(job/'observed_exit.json',dict(actual_observed_exit_code=code,utc=datetime.now(timezone.utc).isoformat(),command=command))
        print(json.dumps(dict(product=product,actual_observed_exit_code=code)),flush=True)
        if code:
            save(directory/'queue_exit.json',dict(actual_observed_exit_code=code,failed_product=product,no_automatic_retry=True));return code
    save(directory/'queue_exit.json',dict(actual_observed_exit_code=0,products=a.products,no_automatic_retry=True));return 0
def main(a):
    if a.worker:return worker(a)
    directory=HERE/'media_processes'/a.queue;directory.mkdir(parents=True,exist_ok=False)
    command=[sys.executable,str(Path(__file__).resolve()),'--worker','--queue',a.queue,'--products',*a.products]
    with (directory/'worker_stdout.log').open('xb') as stream:
        child=subprocess.Popen(command,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    save(directory/'launched.json',dict(pid=child.pid,command=command,source=bind(Path(__file__)),utc=datetime.now(timezone.utc).isoformat(),products=a.products,durable_detached=True))
    print(json.dumps(dict(pid=child.pid,queue=str(directory),products=a.products)))
    return 0
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--worker',action='store_true');p.add_argument('--queue',required=True);p.add_argument('--products',nargs='+',choices=['full','goal','grades','transition','cross_slope'],required=True);raise SystemExit(main(p.parse_args()))
