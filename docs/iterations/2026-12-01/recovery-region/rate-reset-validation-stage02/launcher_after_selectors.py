"""I117: bounded parallel, fresh-process workers, immutable launch/exit records."""
from concurrent.futures import ThreadPoolExecutor, as_completed
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import shutil
import threading
import time

ROOT=Path(__file__).resolve().parents[2]

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def write(p,value):
    with p.open('x') as f: json.dump(value,f,indent=2); f.write('\n')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--campaign',type=Path,required=True)
    ap.add_argument('--stage',choices=['nominal','tilt','rate'],required=True)
    ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--batch-label')
    ap.add_argument('--skip-existing-invalid',action='store_true')
    ap.add_argument('--max-native-crashes',type=int,default=1)
    ap.add_argument('--case-id',action='append',default=[],help='Select exact case IDs within the named stage; repeatable')
    ap.add_argument('--nonzero-only',action='store_true',help='Rate stage: exclude all zero-rate overlap cells')
    args=ap.parse_args()
    campaign=args.campaign.resolve(); batch=campaign/('batch_'+(args.batch_label or args.stage));batch.mkdir(exist_ok=False)
    shutil.copyfile(__file__,batch/'executed_launch_batch.py')
    cases=json.loads((campaign/'cases.json').read_text())['cases']
    selected=[c for c in cases if c['nominal']] if args.stage=='nominal' else [c for c in cases if args.stage in c['views']]
    if args.nonzero_only:
        if args.stage!='rate':raise ValueError('--nonzero-only requires --stage rate')
        selected=[c for c in selected if c['roll_rate_deg_s']!=0]
    if args.case_id:
        requested=set(args.case_id)
        available={c['case_id'] for c in selected}
        if requested-available:raise ValueError('Selected cases are outside filtered stage: '+str(sorted(requested-available)))
        selected=[c for c in selected if c['case_id'] in requested]
    if not selected:raise ValueError('No cases selected')
    current_script=ROOT/'scripts/run-recovery-region.py'
    env=os.environ.copy()
    for k in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:env.pop(k,None)
    env.update(PYTHONDONTWRITEBYTECODE='1',PYTHONFAULTHANDLER='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MUJOCO_GL='egl')
    base=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),
          'python','-B',str(current_script),'worker','--campaign',str(campaign)]
    write(batch/'registered_before.json',dict(stage=args.stage,workers=args.workers,
        cases=[c['case_id'] for c in selected],protocol_sha256=sha(campaign/'protocol.json'),
        runner_sha256=sha(current_script),launcher_sha256=sha(Path(__file__)),
        skip_existing_invalid=args.skip_existing_invalid,max_native_crashes=args.max_native_crashes,
        exact_case_selection=args.case_id,nonzero_only=args.nonzero_only,
        root_review='Four nominal initialization/source checks reviewed before launch; later stages require their own explicit root invocation.'))
    stop=threading.Event();lock=threading.Lock(); native_crashes=[]
    def run(case):
        cid=case['case_id']; destination=campaign/'cases'/cid
        if destination.exists():
            if not (destination/'artifact_manifest.json').exists() and args.skip_existing_invalid:
                prior=list(campaign.glob('batch_*/'+cid+'.exit.json'))
                assert any(json.loads(p.read_text())['returncode']!=0 for p in prior), 'Existing incomplete attempt requires an observed nonzero exit'
                return dict(case_id=cid,retained_original_invalid=True,no_retry=True)
            artifact=json.loads((destination/'artifact_manifest.json').read_text())
            for row in artifact['files']:
                assert sha(ROOT/row['path'])==row['sha256']
            assert artifact['protocol_sha256']==sha(campaign/'protocol.json')
            assert artifact['source_sha256']==sha(current_script)
            return dict(case_id=cid,reused=True,outcome=json.loads((destination/'summary.json').read_text())['outcome'])
        if stop.is_set():return dict(case_id=cid,not_run_after_worker_error=True)
        began=time.monotonic(); command=base+['--case',cid]
        write(batch/(cid+'.launch.json'),dict(command=command,started_unix=time.time()))
        with (batch/(cid+'.stdout.log')).open('xb') as log:
            child=subprocess.Popen(command,cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
            write(batch/(cid+'.pid.json'),dict(pid=child.pid))
            code=child.wait()
        result=dict(case_id=cid,returncode=code,wall_time_s=time.monotonic()-began)
        if code==0: result['outcome']=json.loads((destination/'summary.json').read_text())['outcome']
        else:
            if destination.exists():
                write(destination/'external_process_failure.json',dict(iteration='I-117',classification='invalid_incomplete',returncode=code,reason='Process failure; not a controller fall. No automatic retry.'))
            with lock:
                if code in (-11,139):
                    native_crashes.append(cid)
                    if len(native_crashes)>=args.max_native_crashes:stop.set()
                else:stop.set()
        write(batch/(cid+'.exit.json'),result)
        return result
    outcomes=[]
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        pending={pool.submit(run,c):c['case_id'] for c in selected}
        for future in as_completed(pending):
            try:result=future.result()
            except Exception as e:stop.set();result=dict(case_id=pending[future],coordinator_error=repr(e))
            outcomes.append(result); print(json.dumps(result),flush=True)
    write(batch/'closed.json',dict(stage=args.stage,worker_error=stop.is_set(),native_crashes=native_crashes,outcomes=outcomes))
    if stop.is_set():raise SystemExit(1)

if __name__=='__main__':main()
