"""One registered I114 child and durable actual exit; never retries."""
from pathlib import Path
from datetime import datetime,timezone
import json,os,subprocess,sys,tempfile,traceback
ROOT=Path(__file__).resolve().parents[3]
def write(p,x):
 """Single-writer exclusive JSON publication; rename is the final operation."""
 p=Path(p)
 if p.exists():raise FileExistsError(p)
 temporary=None
 try:
  with tempfile.NamedTemporaryFile(mode='w',dir=p.parent,prefix='.'+p.name+'.',suffix='.tmp',delete=False) as f:
   temporary=Path(f.name);json.dump(x,f,indent=2,sort_keys=True);f.write('\n');f.flush();os.fsync(f.fileno())
  if p.exists():raise FileExistsError(p)
  # This directory/receipt has one registered writer; campaign locking and
  # exclusive attempt directories prevent a competing publisher.
  os.rename(temporary,p)
 except BaseException:
  if temporary is not None:temporary.unlink(missing_ok=True)
  raise
def identity(pid,proc=Path('/proc')):
 try:
  stat=(proc/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
  return None if stat[0]=='Z' else dict(pid=int(pid),start_ticks=int(stat[19]))
 except (OSError,ValueError,IndexError):return None

def main():
 receipt=Path(sys.argv[1]).resolve();r=json.loads(receipt.read_text());directory=receipt.parent
 env=os.environ.copy()
 for name in ('PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD'):env.pop(name,None)
 env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
 try:
  with (directory/'stdout.log').open('xb') as stdout:
   child=subprocess.Popen(r['command'],cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=stdout,stderr=subprocess.STDOUT,close_fds=True)
   write(directory/'child_started.json',dict(utc=datetime.now(timezone.utc).isoformat(),pid=child.pid,identity=identity(child.pid),scope='Canonical micromamba child supervising physical Python process.'))
   code=child.wait()
  write(directory/'observed_exit.json',dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),actual_observed_exit_code=code,command=r['command']))
 except BaseException:
  write(directory/'wrapper_failure.json',dict(traceback=traceback.format_exc(),actual_child_exit_not_inferred=True));raise
if __name__=='__main__':main()
