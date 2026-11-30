"""Durably observe a detachable serial coordinator; no physics policy here."""
from pathlib import Path
from datetime import datetime,timezone
import importlib.util,json,subprocess,sys,traceback
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
s=importlib.util.spec_from_file_location('_i113_coordinator_identity',HERE/'durable_wrapper.py');w=importlib.util.module_from_spec(s);s.loader.exec_module(w)
write=w.write

def main():
 receipt=Path(sys.argv[1]).resolve();r=json.loads(receipt.read_text());out=receipt.parent
 try:
  with (out/'stdout.log').open('xb') as stdout:
   child=subprocess.Popen(r['command'],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=stdout,stderr=subprocess.STDOUT,close_fds=True)
   write(out/'coordinator_started.json',dict(pid=child.pid,identity=w.identity(child.pid),utc=datetime.now(timezone.utc).isoformat()))
   code=child.wait()
  write(out/'observed_exit.json',dict(actual_observed_exit_code=code,utc=datetime.now(timezone.utc).isoformat(),command=r['command'],scope='Coordinator exit separate from each physical child and performance acceptance.'))
 except BaseException:write(out/'monitor_failure.json',dict(traceback=traceback.format_exc(),exit_not_inferred=True));raise
if __name__=='__main__':main()
