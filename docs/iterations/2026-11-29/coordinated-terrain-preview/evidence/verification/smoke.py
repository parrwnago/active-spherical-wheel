"""Old single-row native consumer smoke, no I111 data or dynamics."""
from pathlib import Path
import importlib.util,json,hashlib
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];old=ROOT/'results/simple_terrain_handoff_20261129/campaign/bank_N';out=HERE/'native_smoke_stage01';out.mkdir(exist_ok=False)
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
inputs=[HERE/'verify.py',HERE/'math_checks.py',old/'precision.npz',old/'feature_rows.jsonl',old/'workspace/mirror/model_offroad.xml',old/'workspace/mirror/model_config.json'];save(out/'registered_before_old_row.json',dict(source=bind(Path(__file__)),inputs={str(p):bind(p) for p in inputs},scope='One oldI109 native row, noI111casearrays/no physics; exercises fullcollect_checks return/model/config/frame/inputidentity.'))
s=importlib.util.spec_from_file_location('i111_native_consumer_smoke',HERE/'verify.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
with np.load(old/'precision.npz',allow_pickle=False) as z:p={k:z[k][:1].copy() for k in z.files}
row=json.loads((old/'feature_rows.jsonl').open().readline());d=json.loads((HERE/'definitions.json').read_text());report=m.collect_checks(p,[row],'N',old/'workspace/mirror/model_offroad.xml',d);assert report['passed'];save(out/'report.json',dict(passed=True,result=report,scope='Oneoldnative consumer setup smoke only; notnewfeaturevalidation orsimulation.'));print('native single-row consumer smoke passed')
