"""Read-only RSS sampling of a registered child and its direct descendants."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,time

def write(path,value):
    with Path(path).open('x') as stream:
        json.dump(value,stream,indent=2,sort_keys=True);stream.write('\n')

def identity(pid):
    try:
        fields=(Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
        return {'pid':int(pid),'start_ticks':int(fields[19])}
    except (OSError,ValueError,IndexError):return None

def known_tree(root):
    if identity(root['pid'])!=root:return []
    pending=[root['pid']];seen=set();values=[]
    while pending:
        pid=pending.pop()
        if pid in seen:continue
        seen.add(pid);process=Path('/proc')/str(pid);ident=identity(pid)
        if ident is None:continue
        try:
            selected={}
            for line in (process/'status').read_text().splitlines():
                key,value=line.split(':',1)
                if key in ('Name','State','Threads'):selected[key]=value.strip()
                elif key in ('VmRSS','VmHWM','VmSwap','RssAnon','RssFile','RssShmem'):
                    selected[key+'_bytes']=int(value.split()[0])*1024
            if identity(pid)!=ident:continue
            values.append({'identity':ident,'status':selected})
            # Discover only descendants of already known PIDs. No process
            # command arguments, environments or broad /proc scan are read.
            pending.extend(int(x) for x in (process/'task'/str(pid)/'children').read_text().split())
        except (OSError,ValueError):continue
    return values

def available_memory():
    for line in Path('/proc/meminfo').read_text().splitlines():
        if line.startswith('MemAvailable:'):return int(line.split()[1])*1024
    return None

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--process-dir',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--interval-s',type=float,default=30.)
    args=ap.parse_args()
    if not 5.<=args.interval_s<=60.:raise ValueError('Use a 5–60 second diagnostic interval')
    process=args.process_dir.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    started=process/'child_started.json';before=started.read_bytes();child=json.loads(before)
    root=child['identity'];assert root is not None and int(child['pid'])==root['pid']
    registration={'iteration':'I-114','utc':datetime.now(timezone.utc).isoformat(),
                  'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  'child_started_sha256':hashlib.sha256(before).hexdigest(),
                  'registered_root_identity':root,'interval_s':args.interval_s,
                  'scope':'External read-only known-child subtree RSS/status sampling. '
                          'No controller/physics input or timing changes, no process arguments/environment scan. '
                          'Family RSS sum can double-count shared pages; no exact plant-RSS or memory guarantee.'}
    write(out/'registered_before_sampling.json',registration)
    peak_sum=0;minimum_available=None;samples=0;last=-float('inf');observed=None
    with (out/'samples.jsonl').open('x') as stream:
        while True:
            if (process/'observed_exit.json').exists():
                observed=json.loads((process/'observed_exit.json').read_text())
            if time.monotonic()-last>=args.interval_s or observed is not None:
                values=known_tree(root);rss=sum(v['status'].get('VmRSS_bytes',0) for v in values)
                available=available_memory();peak_sum=max(peak_sum,rss)
                if available is not None:minimum_available=available if minimum_available is None else min(minimum_available,available)
                row={'utc':datetime.now(timezone.utc).isoformat(),'processes':values,
                     'known_subtree_rss_sum_bytes':rss,'MemAvailable_bytes':available,
                     'actual_child_exit_observed':observed is not None}
                stream.write(json.dumps(row,sort_keys=True)+'\n');stream.flush();samples+=1;last=time.monotonic()
            if observed is not None:break
            # A stale root never attaches to a reused PID. The durable wrapper
            # remains responsible for publishing its actual observed exit.
            time.sleep(1.)
    assert started.read_bytes()==before
    assert hashlib.sha256(Path(__file__).read_bytes()).hexdigest()==registration['source_sha256']
    write(out/'report.json',{'iteration':'I-114','closed':True,'samples':samples,
          'actual_child_observed_exit':observed['actual_observed_exit_code'],
          'peak_known_subtree_rss_sum_bytes':peak_sum,'minimum_available_memory_bytes':minimum_available,
          'registered_root_identity':root,'source_and_child_registration_unchanged':True,
          'scope':registration['scope'],'no_new_physics_or_command_change':True})

if __name__=='__main__':main()
