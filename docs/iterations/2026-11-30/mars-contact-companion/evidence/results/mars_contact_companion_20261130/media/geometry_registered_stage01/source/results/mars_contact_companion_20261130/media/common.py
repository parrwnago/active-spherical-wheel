"""I115 media provenance helpers. Never modify or import old study helpers."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import hashlib,json,datetime,shutil
ROOT=Path(__file__).resolve().parents[3]
BASE=ROOT/'results/mars_contact_companion_20261130'
HERE=BASE/'media'

def digest(path):
    p=Path(path);h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(4<<20),b''):h.update(block)
    return {'path':str(p.relative_to(ROOT)), 'bytes':p.stat().st_size,'sha256':h.hexdigest()}

def write_json(path,value):
    p=Path(path);p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(value,indent=2,sort_keys=True)+'\n')

def utc():return datetime.datetime.now(datetime.timezone.utc).isoformat()

def register(stage,source_paths,input_paths,purpose):
    out=HERE/stage
    if out.exists():raise FileExistsError(out)
    out.mkdir(parents=True)
    sources=[]
    for p in source_paths:
        p=Path(p);d=digest(p);target=out/'source'/p.relative_to(ROOT)
        target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,target);sources.append(d)
    result={'iteration':'I-115','utc':utc(),'purpose':purpose,'sources':sources,
            'inputs':[digest(p) for p in input_paths],'old_I114_immutable':True,'no_physics':True}
    write_json(out/'registration.json',result);return out/'registration.json'

def verify(reg):
    d=json.loads(Path(reg).read_text())
    for item in d['sources']+d['inputs']:
        actual=digest(ROOT/item['path'])
        if actual!=item:raise RuntimeError('Binding changed: '+item['path'])
    return d
