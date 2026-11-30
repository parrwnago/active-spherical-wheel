"""Detach or attach the I113 coordinator without overwriting physical attempts."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,subprocess,sys,time
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('_i113_launcher_identity',HERE/'durable_wrapper.py');w=importlib.util.module_from_spec(s);s.loader.exec_module(w)

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--protocol',type=Path,required=True);ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--run',action='store_true');args=ap.parse_args()
 if not args.run:raise ValueError('Root GO and explicit --run required')
 campaign=args.campaign.resolve();protocol=args.protocol.resolve()
 if (campaign/'outputs_sealed.json').exists():print(json.dumps(dict(already_sealed=True,no_new_process=True)));return
 launches=HERE/'coordinator_launches';launches.mkdir(exist_ok=True)
 for old in sorted(launches.iterdir()):
  receipt=old/'registered_before.json';started=old/'coordinator_started.json'
  if not(receipt.exists() and started.exists()) or (old/'observed_exit.json').exists():continue
  prior=json.loads(receipt.read_text());ident=json.loads(started.read_text()).get('identity')
  if prior.get('campaign')==str(campaign) and ident is not None and w.identity(ident['pid'])==ident:
   print(json.dumps(dict(coordinator_already_running=True,coordinator_pid=ident['pid'],launch_directory=str(old),no_new_process=True)));return
 out=launches/str(time.time_ns());out.mkdir();command=[str(ROOT/'.venv/bin/python'),str(HERE/'batch.py'),'--protocol',str(protocol),'--campaign',str(campaign),'--run']
 receipt=out/'registered_before.json'
 w.write(receipt,dict(utc=datetime.now(timezone.utc).isoformat(),command=command,campaign=str(campaign),protocol=str(protocol),start_new_session=True,root_go_required=True,coordinator_metadata_outside_campaign_seal=True))
 with (out/'monitor.stdout.log').open('xb') as stdout:child=subprocess.Popen([str(ROOT/'.venv/bin/python'),str(HERE/'coordinator_monitor.py'),str(receipt)],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=stdout,stderr=subprocess.STDOUT,start_new_session=True,close_fds=True)
 w.write(out/'detached_launch_observed.json',dict(monitor_pid=child.pid,identity=w.identity(child.pid),actual_exit_pending=True))
 print(json.dumps(dict(monitor_pid=child.pid,launch_directory=str(out),resume_semantics='Valid closed jobs skipped; live physical wrapper attached; unknown/nonzero/integrityfailure stops, never retries.')))
if __name__=='__main__':main()
