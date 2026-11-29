"""Execute one I90 registered offline private-model audit, retaining true exit."""
from pathlib import Path
from datetime import datetime,timezone
import json
import os
import subprocess

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def main():
    reg=BASE/'protocol/frozen_stage02/registration.json'
    launch=BASE/'protocol/prediction_launch.json'
    if launch.exists():raise FileExistsError(launch)
    command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),
        'python',str(BASE/'prediction/run_predictions.py'),'--registration',str(reg),
        '--output',str(BASE/'prediction/completed_stage02'),'--run']
    env=os.environ.copy()
    for name in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):env.pop(name,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    launch.write_text(json.dumps(dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),command=command,
        scope='One private MuJoCo46hold replay, no Gazebo trajectory or model/gate search.'),indent=2)+'\n')
    with (BASE/'protocol/prediction_stdout.log').open('x') as stream:
        run=subprocess.run(command,cwd=ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT)
    receipt=dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),actual_observed_exit_code=run.returncode,command=command)
    (BASE/'protocol/prediction_observed_exit.json').write_text(json.dumps(receipt,indent=2)+'\n')
    print(json.dumps(receipt),flush=True)
    if run.returncode:raise SystemExit(run.returncode)


if __name__=='__main__':main()
