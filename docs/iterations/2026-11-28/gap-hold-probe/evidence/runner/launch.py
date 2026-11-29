"""Serial I94 native then conditional release arm; preserve actual exits."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib
import json
import os
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent


def save(path,value):
    with path.open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def main():
    if sys.argv[1:]!=['--run']:raise ValueError('Explicit --run after root go required')
    campaign=BASE/'campaign';campaign.mkdir(exist_ok=False)
    protocol=BASE/'protocol/frozen_stage01/protocol.json'
    env=os.environ.copy()
    for name in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:env.pop(name,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    native=campaign/'native45_stage01'
    commands=[]
    for variant,folder in [('native','native45_stage01'),('release','release45_stage01')]:
        command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),
            'python',str(HERE/'run_probe.py'),'--protocol',str(protocol),'--variant',variant,
            '--output',str(campaign/folder),'--run']
        if variant=='release':command+=['--native',str(native)]
        commands.append((variant,folder,command))
    save(campaign/'registered_launch.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),
        commands=commands,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        protocol_sha256=hashlib.sha256(protocol.read_bytes()).hexdigest(),
        sequencing='Native mustexit0andall79prefixmatchbeforecandidate. No retry/sweep.',
        environment_overrides={'unset':['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'],
                               'set':{'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}}))
    for variant,folder,command in commands:
        if variant=='release':
            outcome=json.loads((native/'outcome.json').read_text())
            if not(outcome['native_all79_prefix_exact'] and outcome['integrity_passed'] and outcome['physical_horizon_reached']):
                raise AssertionError('Native proofgatefailed; do not launchcandidate')
        print(f'Launching I94 {variant}45s, original133sreference',flush=True)
        with (campaign/(folder+'.stdout.log')).open('xb') as f:
            observed=subprocess.run(command,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
        save(campaign/(folder+'.observed_exit.json'),dict(iteration='I-94',variant=variant,
            utc=datetime.now(timezone.utc).isoformat(),actual_observed_exit_code=observed.returncode,
            command=command,source='subprocess.run returncode'))
        print(json.dumps(dict(variant=variant,observed_exit=observed.returncode)),flush=True)
        if observed.returncode:raise SystemExit(observed.returncode)
    save(campaign/'observed_pair_completion.json',dict(iteration='I-94',bothprocessesexit0=True,
        acceptance_not_automatic=True,physical_horizon_per_arm_s=45.,full_route_goal_acceptance=False))


if __name__=='__main__':main()
