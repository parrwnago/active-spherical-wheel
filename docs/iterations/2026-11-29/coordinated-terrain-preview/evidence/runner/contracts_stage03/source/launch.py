"""Launch one frozen I111 job detached, after explicit root GO."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import importlib.util
import json
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent


def save(path,value):
    with Path(path).open('x') as f: json.dump(value,f,indent=2,sort_keys=True);f.write('\n')


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--job',required=True)
    ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--native',type=Path)
    ap.add_argument('--run',action='store_true');args=ap.parse_args()
    if not args.run: raise ValueError('Root GO and explicit --run required')
    spec=importlib.util.spec_from_file_location('_i111_launch_runner',HERE/'run_case.py')
    r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)
    protocol=BASE/'protocol/frozen_stage01/protocol.json';_,job=r.preflight(protocol,args.job)
    campaign=args.campaign.resolve();campaign.mkdir(parents=True,exist_ok=True)
    native=args.native.resolve() if args.native else campaign/job['native_job']
    if job['variant']!='N': r.require_native(native,job,protocol)
    current=campaign/'bank_C'
    if job['variant']=='P': r.require_current(current,protocol)
    output=campaign/job['job_id'];assert not output.exists(),'Never overwrite an earlier attempt'
    launch=campaign/'processes'/job['job_id'];launch.mkdir(parents=True,exist_ok=False)
    command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',
        str(HERE/'run_case.py'),'--protocol',str(protocol),'--job',job['job_id'],'--output',str(output),'--run']
    if job['variant']!='N': command+=['--native',str(native)]
    if job['variant']=='P': command+=['--current',str(current)]
    receipt=launch/'registered_before_physics.json'
    save(receipt,dict(iteration='I-111',utc=datetime.now(timezone.utc).isoformat(),job=job,
        command=command,protocol_sha256=r.sha(protocol),root_go_required=True,physics_started=False,
        launch_mode='One detached physical process; no parallel physics or automatic retry.'))
    with (launch/'wrapper.stdout.log').open('xb') as f:
        child=subprocess.Popen([str(ROOT/'.venv/bin/python'),str(HERE/'durable_wrapper.py'),str(receipt)],
            cwd=ROOT,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,close_fds=True)
    save(launch/'detached_launch_observed.json',dict(utc=datetime.now(timezone.utc).isoformat(),
        wrapper_pid=child.pid,start_new_session=True,actual_exit_pending=True))
    print(json.dumps(dict(job=job['job_id'],wrapper_pid=child.pid,launch_directory=str(launch))))


if __name__=='__main__': main()
