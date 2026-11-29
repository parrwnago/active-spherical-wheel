"""One detached I104 process and durable observed exit; no control policy here."""
from pathlib import Path
from datetime import datetime,timezone
import json,os,subprocess,sys

ROOT=Path(__file__).resolve().parents[3]


def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')


def main():
    receipt=Path(sys.argv[1]).resolve();registered=json.loads(receipt.read_text());directory=receipt.parent
    env=os.environ.copy()
    for key in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:env.pop(key,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    with (directory/'stdout.log').open('xb') as f:
        observed=subprocess.run(registered['command'],cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
    save(directory/'observed_exit.json',dict(iteration='I-104',utc=datetime.now(timezone.utc).isoformat(),actual_observed_exit_code=observed.returncode,command=registered['command']))


if __name__=='__main__':main()
