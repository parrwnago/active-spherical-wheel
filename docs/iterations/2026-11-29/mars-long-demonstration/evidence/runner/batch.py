"""Serial I114 batch; attach/resume existing attempts without overwrites/retries."""
from contextlib import contextmanager
from pathlib import Path
from datetime import datetime,timezone
import argparse,fcntl,importlib.util,json,os,subprocess,sys,time,traceback
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent

def module(path,name):
 s=importlib.util.spec_from_file_location(name,path);r=importlib.util.module_from_spec(s);sys.modules[name]=r;s.loader.exec_module(r);return r
runner=module(HERE/'run_case.py','_i114_batch_runner');wrapper=module(HERE/'durable_wrapper.py','_i114_batch_wrapper')
write=wrapper.write

def process_alive(saved,reader=wrapper.identity):
 return saved is not None and reader(saved['pid'])==saved
@contextmanager
def campaign_lock(campaign):
 path=campaign/'.batch.lock'
 with path.open('a') as f:
  try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
  except BlockingIOError:raise RuntimeError('Another I114 coordinator holds this campaign lock')
  try:yield
  finally:fcntl.flock(f,fcntl.LOCK_UN)

def validate_closed(campaign,job,protocol):
 process=campaign/'processes'/job['job_id'];out=campaign/job['job_id'];exit=json.loads((process/'observed_exit.json').read_text())
 if exit['actual_observed_exit_code']!=0:raise RuntimeError('Physical attempt exited nonzero; retain it and stop before any repeat')
 outcome=json.loads((out/'outcome.json').read_text());close=json.loads((out/'lifecycle_receipt.json').read_text())
 if not(outcome['job_id']==job['job_id'] and outcome['recording_saved'] and outcome['integrity_passed'] and outcome['source_inputs_unchanged'] and outcome['native_output_policy_unchanged'] and outcome['protocol_sha256']==runner.sha(protocol) and close['physical_close_succeeded'] and not close['close_errors']):raise RuntimeError('Closed recording/cleanup integrity failed')
 if not outcome['physical_horizon_reached'] and not outcome.get('physical_failure'):raise RuntimeError('Truncated recording lacks a scientific failure reason')
 if job['job_id']==runner.SETTINGS['lead'] and not(outcome['physical_horizon_reached'] and outcome['lead_I109_all50_exact'] and not outcome['physical_failure']):raise RuntimeError('Lead mustfinish andpass all50 byteparity before any further jobs')
 return outcome

def launch_job(campaign,job,protocol):
 out=campaign/job['job_id'];process=campaign/'processes'/job['job_id']
 if out.exists() or process.exists():raise FileExistsError('Never overwrite or retry an existing physical attempt')
 process.mkdir(parents=True,exist_ok=False)
 command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(HERE/'run_case.py'),'--protocol',str(protocol),'--job',job['job_id'],'--output',str(out),'--run']
 receipt=process/'registered_before_physics.json';write(receipt,dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),job=job,command=command,protocol_sha256=runner.sha(protocol),root_go_required=True,no_retry=True))
 with (process/'wrapper.stdout.log').open('xb') as stdout:
  child=subprocess.Popen([str(ROOT/'.venv/bin/python'),str(HERE/'durable_wrapper.py'),str(receipt)],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=stdout,stderr=subprocess.STDOUT,start_new_session=True,close_fds=True)
 write(process/'detached_launch_observed.json',dict(utc=datetime.now(timezone.utc).isoformat(),wrapper_pid=child.pid,identity=wrapper.identity(child.pid),start_new_session=True))
 return child.pid

def existing_state(process):
 if (process/'observed_exit.json').exists():return 'closed'
 launch=process/'detached_launch_observed.json'
 if launch.exists() and process_alive(json.loads(launch.read_text()).get('identity')):return 'running_wrapper'
 child=process/'child_started.json'
 if child.exists() and process_alive(json.loads(child.read_text()).get('identity')):return 'child_live_without_observer'
 return 'exit_unobserved'

def wait_closed(campaign,job,protocol,emit):
 process=campaign/'processes'/job['job_id'];last=-float('inf')
 while True:
  state=existing_state(process)
  if state=='closed':return validate_closed(campaign,job,protocol)
  if state!='running_wrapper':raise RuntimeError('Existing attempt has no durable observed exit ('+state+'); stop, never infer success or relaunch')
  if time.monotonic()-last>=30:emit(dict(job=job['job_id'],state='running_existing_child'));last=time.monotonic()
  time.sleep(1.)

def seal_campaign(campaign,protocol,outcomes):
 files={str(p.relative_to(campaign)):runner.binding(p) for p in sorted(campaign.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}
 value=dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),protocol_sha256=runner.sha(protocol),relative_base='campaign',files=files,jobs={key:dict(actual_observed_exit_code=0,physical_horizon_reached=row['physical_horizon_reached'],physical_failure=row['physical_failure'],integrity_passed=True,completion_is_not_acceptance=True) for key,row in outcomes.items()},no_controller_or_default_change=True,no_retries=True,all_predeclared_cases_retained=True)
 write(campaign/'outputs_sealed.json',value);return value

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--protocol',type=Path,required=True);ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--run',action='store_true');args=ap.parse_args()
 if not args.run:raise ValueError('Explicit rootGO and --run required')
 protocol=args.protocol.resolve();campaign=args.campaign.resolve()
 if (campaign/'outputs_sealed.json').exists():
  value=json.loads((campaign/'outputs_sealed.json').read_text());assert value['protocol_sha256']==runner.sha(protocol)
  for name,item in value['files'].items():assert runner.binding(campaign/name)==item,name
  print(json.dumps(dict(iteration='I-114',already_sealed=True,new_physics=False)));return
 campaign.mkdir(parents=True,exist_ok=True)
 with campaign_lock(campaign):
  for job in runner.JOBS:runner.preflight(protocol,job['job_id'])
  attempts=campaign/'batch_attempts';attempts.mkdir(exist_ok=True);number=1
  while (attempts/f'stage{number:02d}').exists():number+=1
  attempt=attempts/f'stage{number:02d}';attempt.mkdir()
  write(attempt/'registered_before.json',dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),protocol_sha256=runner.sha(protocol),resume_existing_attempts=True,no_retry=True,order=[x['job_id'] for x in runner.JOBS]))
  events=(attempt/'events.jsonl').open('x')
  def emit(x):
   x=dict(utc=datetime.now(timezone.utc).isoformat(),**x);events.write(json.dumps(x,sort_keys=True)+'\n');events.flush();print(json.dumps(x),flush=True)
  outcomes={}
  try:
   for job in runner.JOBS:
    process=campaign/'processes'/job['job_id'];out=campaign/job['job_id']
    if not process.exists():
     if out.exists():raise RuntimeError('Unregistered existing output; refuse overwrite')
     pid=launch_job(campaign,job,protocol);emit(dict(job=job['job_id'],state='launched',wrapper_pid=pid))
    else:emit(dict(job=job['job_id'],state='resume_existing_attempt'))
    outcomes[job['job_id']]=wait_closed(campaign,job,protocol,emit);row=outcomes[job['job_id']]
    emit(dict(job=job['job_id'],state='closed',actual_observed_exit_code=0,physical_horizon_reached=row['physical_horizon_reached'],physical_failure=row['physical_failure']))
   for job in runner.JOBS:runner.preflight(protocol,job['job_id'])
   write(attempt/'completed.json',dict(all_recordings_valid=True,case_count=len(runner.JOBS),completion_is_not_acceptance=True));events.close();seal=seal_campaign(campaign,protocol,outcomes)
   print(json.dumps(dict(iteration='I-114',all_cases_closed=True,case_count=len(runner.JOBS),seal_sha256=runner.sha(campaign/'outputs_sealed.json'),files=len(seal['files']))),flush=True)
  except BaseException:
   write(attempt/'failure.json',dict(traceback=traceback.format_exc(),no_retry=True,closed_jobs=list(outcomes)));raise
  finally:events.close()
if __name__=='__main__':main()
