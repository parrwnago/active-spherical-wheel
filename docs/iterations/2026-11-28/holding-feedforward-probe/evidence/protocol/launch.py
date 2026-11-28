"""Serially run one fresh N/H pair, preserving actual subprocess exits."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json
import os
import subprocess

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def save(path,value):
    with path.open('x') as f:json.dump(value,f,indent=2,sort_keys=True);f.write('\n')


def now():return datetime.now(timezone.utc).isoformat()


def main():
    registration=BASE/'protocol/frozen_stage01/registration.json'
    campaign=BASE/'campaign';campaign.mkdir(exist_ok=False);(campaign/'runs').mkdir()
    environment=os.environ.copy()
    for name in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):environment.pop(name,None)
    environment.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    prefix=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),
        'python',str(BASE/'runner/run_case.py'),'--registration',str(registration)]
    save(campaign/'registered_launch.json',dict(iteration='I-89',utc=now(),execution_order=['N','H'],
        registration_sha256=hashlib.sha256(registration.read_bytes()).hexdigest(),
        launcher_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        baseline_gate='NativeN106.5sprefix/all79 byte-exact oldB060 with terminalmask exception',no_parameter_search=True,
        removed_environment_names=['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'],
        thread_limits={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}))
    exits={}
    for arm in ('N','H'):
        if arm=='H':
            n=json.loads((campaign/'runs/N/outcome.json').read_text())
            assert n['baseline_all79_exact'] and n['physical_horizon_reached']
        command=prefix+['--arm',arm,'--output',str(campaign/'runs'/arm),'--run']
        if arm=='H':command+=['--native-baseline',str(campaign/'runs/N')]
        save(campaign/(arm+'.launch.json'),dict(iteration='I-89',arm=arm,utc=now(),command=command))
        print(json.dumps(dict(launching=arm,utc=now())),flush=True)
        with (campaign/(arm+'.stdout.log')).open('x') as log:
            process=subprocess.run(command,cwd=ROOT,env=environment,stdout=log,stderr=subprocess.STDOUT)
        exits[arm]=process.returncode
        save(campaign/(arm+'.observed_exit.json'),dict(iteration='I-89',arm=arm,utc=now(),actual_observed_exit_code=process.returncode,command=command))
        print(json.dumps(dict(completed_process=arm,actual_exit=process.returncode,utc=now())),flush=True)
        if process.returncode!=0:break
    save(campaign/'launch_completed.json',dict(iteration='I-89',utc=now(),actual_observed_exits=exits,no_outcome_tuning_or_retry=True))
    if exits!={'N':0,'H':0}:raise SystemExit(2)


if __name__=='__main__':main()
