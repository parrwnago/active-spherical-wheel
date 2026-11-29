"""Later analysis-only name-binding correction of frozen I109 verifier.

Supplies its already registered old.enabled_held_step helper under the bare
name used by copied policy arithmetic. No formula, gate, tolerance or data edits.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,sys
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];ORIGINAL=BASE/'verification/verify.py'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def load(bound=True):
 s=importlib.util.spec_from_file_location('i109_later_bound_independent',ORIGINAL);m=importlib.util.module_from_spec(s);sys.modules[s.name]=m;s.loader.exec_module(m)
 if bound:m.enabled_held_step=m.old.enabled_held_step
 return m
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();stage=BASE/'analysis/verification_binding_stage01';stage.mkdir(exist_ok=False);regpath=BASE/'verification/registered_stage01/registration.json';reg=json.loads(regpath.read_text());inherited=reg['sources']
 assert all(bind(ROOT/p)==v for p,v in inherited.items());registration=dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),wrapper=bind(Path(__file__)),original_frozen_verifier=bind(ORIGINAL),inherited_registered_sources=inherited,binding='module.enabled_held_step = module.old.enabled_held_step',scope='Analysis-only bare-name binding correction; original frozen file unchanged, formulas/thresholds/tolerances unchanged. No dynamics. Root identified before I109 new evaluation arrays.',new_evaluation_arrays_read=False,planned_output=str(a.output.resolve()));(stage/'registration_before_arrays.json').write_text(json.dumps(registration,indent=2)+'\n');m=load();m.run(a);assert bind(ORIGINAL)==registration['original_frozen_verifier'];assert all(bind(ROOT/p)==v for p,v in inherited.items());(stage/'closure.json').write_text(json.dumps(dict(original_frozen_verifier_unchanged=True,binding_only=True,result_report=bind(a.output/'report.json')),indent=2)+'\n')
if __name__=='__main__':main()
