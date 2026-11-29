"""Later display-only scope qualification; frozen I112 consumer source stays intact."""
from pathlib import Path
import argparse,hashlib,json,sys,types
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];ORIGINAL=BASE/'publication/findings.py'
REPLACEMENTS={
 'Existing native flat and bank recordings; no new Gazebo episodes, controller, planner, gains or sensor changes.':'Existing native recordings only; this private predictor is separate from native LQR/120ms geometric preview and I111 C/P.',
 'An apparent PASS is not a derivative, optimizer, contact stability or hardware certificate. A failure stops the conditional next step.':'Failure blocks future planning with this model; it does not explain or cause native tracking error or the I111 regression.'}
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def main(a):
 receipt=BASE/'analysis/reading_scope_stage01';receipt.mkdir(exist_ok=False);source=ORIGINAL.read_text();modified=source
 for before,after in REPLACEMENTS.items():assert modified.count(before)==1;modified=modified.replace(before,after)
 restore=modified
 for before,after in REPLACEMENTS.items():restore=restore.replace(after,before)
 assert restore==source
 save(receipt/'registered_before_reports.json',dict(wrapper_source=bind(Path(__file__)),frozen_original=bind(ORIGINAL),runtime_source_sha256=hashlib.sha256(modified.encode()).hexdigest(),inputs={str(p):bind(p) for p in [a.report,a.report.with_name('signals.npz'),a.comparison]},replacements=REPLACEMENTS,scope='Two explanatory sentences only; plot data, metric definitions, windows, gates and format unchanged. Later scope clarification, not exact original frozen display source.'))
 (receipt/'runtime_findings_source.py').write_text(modified);m=types.ModuleType('i112_later_reading_scope');m.__file__=str(ORIGINAL);sys.modules[m.__name__]=m;exec(compile(modified,str(ORIGINAL),'exec'),m.__dict__);original_hash=bind(ORIGINAL);m.main(a);assert bind(ORIGINAL)==original_hash;save(receipt/'closure.json',dict(frozen_source_unchanged=True,text_only_scope_qualification=True,output_manifest=bind(a.output/'artifact_manifest.json')))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--report',type=Path,required=True);p.add_argument('--comparison',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a)
