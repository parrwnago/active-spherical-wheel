"""Run the fixed I91 nine-case suite serially with actual exit receipts."""
from pathlib import Path
from datetime import datetime,timezone
import json,os,subprocess,hashlib
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True);f.write('\n')


def now():return datetime.now(timezone.utc).isoformat()


def main():
    reg=BASE/'protocol/frozen_stage01/registration.json';r=json.loads(reg.read_text())
    campaign=BASE/'campaign';campaign.mkdir(exist_ok=False);(campaign/'runs').mkdir()
    env=os.environ.copy()
    for key in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):env.pop(key,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUNBUFFERED='1',PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',MUJOCO_GL='egl')
    save(campaign/'registered_launch.json',dict(iteration='I-91',utc=now(),order=r['execution_order'],registration_sha256=hashlib.sha256(reg.read_bytes()).hexdigest(),execution='Serial; allcases run regardlessperformance afterleadidentitygate. Oneattempt percase.'))
    exits={};lead=campaign/'runs'/r['lead_case_id'];gate=True
    for case in r['execution_order']:
        if case!=r['lead_case_id']:
            p=json.loads((lead/'outcome.json').read_text());gate=p['baseline_all79_exact'] and p['post_run_integrity_passed'] and p['physical_horizon_reached']
            if not gate:break
        command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(BASE/'runner/run_case.py'),'--registration',str(reg),'--case',case,'--output',str(campaign/'runs'/case),'--run']
        if case!=r['lead_case_id']:command+=['--baseline',str(lead)]
        save(campaign/(case+'.launch.json'),dict(iteration='I-91',case_id=case,utc=now(),command=command))
        print(json.dumps(dict(launching=case,utc=now())),flush=True)
        with (campaign/(case+'.stdout.log')).open('x') as f:p=subprocess.run(command,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
        exits[case]=p.returncode
        save(campaign/(case+'.observed_exit.json'),dict(iteration='I-91',case_id=case,utc=now(),actual_observed_exit_code=p.returncode,command=command))
        print(json.dumps(dict(completed_process=case,actual_exit=p.returncode,utc=now())),flush=True)
        if case==r['lead_case_id'] and p.returncode!=0:gate=False;break
    save(campaign/'launch_completed.json',dict(iteration='I-91',utc=now(),actual_observed_exits=exits,lead_gate_passed=gate,planned_cases=9,attempted_cases=len(exits),performance_never_used_to_skip=True))
    if len(exits)!=9 or any(exits.values()):raise SystemExit(2)


if __name__=='__main__':main()
