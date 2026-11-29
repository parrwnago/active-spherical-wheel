"""Continue I91 after a verified post-record lead console error; never rerun it."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,os,subprocess
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]


def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,sort_keys=True);f.write('\n')


def now():return datetime.now(timezone.utc).isoformat()


def main():
    reg=BASE/'protocol/frozen_stage02/registration.json';r=json.loads(reg.read_text());campaign=BASE/'campaign'
    recovery=json.loads((campaign/'lead_console_recovery_stage02.json').read_text())
    assert recovery['all79_baseline_exact'] and recovery['original133s_physics_complete'] and not recovery['physical_rerun']
    old=json.loads((campaign/'launch_completed.json').read_text());assert old['actual_observed_exits']=={'eight_m100_N':1}
    env=os.environ.copy()
    for key in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):env.pop(key,None)
    env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUNBUFFERED='1',PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',MUJOCO_GL='egl')
    save(campaign/'resume_registered_stage02.json',dict(iteration='I-91',utc=now(),registration_sha256=hashlib.sha256(reg.read_bytes()).hexdigest(),
        original_lead_exit=1,lead_physics_reused=True,remaining_order=r['execution_order'][1:],scope='Finalconsoleformattingfix only; preserve oldlead/source/exit, no newphysicallead or policyretry.'))
    lead=campaign/'runs'/r['lead_case_id'];out=json.loads((lead/'outcome.json').read_text())
    assert out['baseline_all79_exact'] and out['post_run_integrity_passed'] and out['physical_horizon_reached']
    exits=dict(old['actual_observed_exits'])
    for case in r['execution_order'][1:]:
        command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(BASE/'runner/run_case.py'),'--registration',str(reg),'--case',case,'--output',str(campaign/'runs'/case),'--baseline',str(lead),'--run']
        save(campaign/(case+'.launch.json'),dict(iteration='I-91',case_id=case,utc=now(),command=command))
        print(json.dumps(dict(launching=case,utc=now())),flush=True)
        with (campaign/(case+'.stdout.log')).open('x') as f:p=subprocess.run(command,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
        exits[case]=p.returncode
        save(campaign/(case+'.observed_exit.json'),dict(iteration='I-91',case_id=case,utc=now(),actual_observed_exit_code=p.returncode,command=command))
        print(json.dumps(dict(completed_process=case,actual_exit=p.returncode,utc=now())),flush=True)
    save(campaign/'resume_completed_stage02.json',dict(iteration='I-91',utc=now(),actual_observed_exits=exits,planned_cases=9,attempted_cases=len(exits),lead_actual_exit1_retained=True,lead_scientific_record_recovered=True,performance_never_used_to_skip=True))
    if len(exits)!=9 or any(value for case,value in exits.items() if case!=r['lead_case_id']):raise SystemExit(2)


if __name__=='__main__':main()
