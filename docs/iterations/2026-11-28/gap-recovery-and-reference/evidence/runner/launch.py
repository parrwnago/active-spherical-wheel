"""Execute only the four fixed initial I95 jobs, serially after root GO."""
from pathlib import Path
from datetime import datetime,timezone
import json
import os
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent


def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def main():
    if sys.argv[1:]!=['--run']:raise ValueError('Explicit --run requires root GO after preflight')
    import importlib.util
    spec=importlib.util.spec_from_file_location('_i95_launcher_runner',HERE/'run_case.py');r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)
    campaign=BASE/'campaign_stage02';campaign.mkdir(exist_ok=False);protocol=BASE/'protocol/frozen_stage03/protocol.json'
    env=os.environ.copy()
    for key in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:env.pop(key,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    commands=[]
    for job in r.JOBS:
        command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(HERE/'run_case.py'),
                 '--protocol',str(protocol),'--job',job['job_id'],'--output',str(campaign/job['job_id']),'--run']
        if job['variant']!='N':command+=['--native',str(campaign/job['native_job'])]
        commands.append(dict(job=job,command=command))
    save(campaign/'registered_launch.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        protocol_sha256=r.sha(protocol),commands=commands,sequencing='Serial freshN before eachfeature; no automatic broader or combined tests.',
        environment=dict(unset=['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'],set=dict(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))))
    for entry in commands:
        job,command=entry['job'],entry['command'];name=job['job_id']
        print('Launching I95 '+name,flush=True)
        with (campaign/(name+'.stdout.log')).open('xb') as f:observed=subprocess.run(command,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
        save(campaign/(name+'.observed_exit.json'),dict(iteration='I-95',job_id=name,utc=datetime.now(timezone.utc).isoformat(),actual_observed_exit_code=observed.returncode,command=command))
        print(json.dumps(dict(job=name,observed_exit=observed.returncode)),flush=True)
        if observed.returncode:raise SystemExit(observed.returncode)
        if job['variant']!='N':
            feature='gap' if job['variant']=='G' else 'reference'
            output=BASE/'evaluation'/('completed_'+feature+'_stage01')
            eval_command=[str(ROOT/'.venv/bin/python'),str(BASE/'evaluation/evaluate.py'),'--feature',feature,
                          '--native',str(campaign/job['native_job']),'--candidate',str(campaign/name),'--output',str(output)]
            with (campaign/(name+'.evaluation.stdout.log')).open('xb') as f:evaluated=subprocess.run(eval_command,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
            save(campaign/(name+'.evaluation.observed_exit.json'),dict(command=eval_command,actual_observed_exit_code=evaluated.returncode))
            print(json.dumps(dict(job=name,evaluation_exit=evaluated.returncode)),flush=True)
            if evaluated.returncode:raise SystemExit(evaluated.returncode)
    save(campaign/'observed_initial_completion.json',dict(iteration='I-95',four_processes_exit0=True,gate_success_not_automatic=True,no_combined_or_broader_launch=True))


if __name__=='__main__':main()
