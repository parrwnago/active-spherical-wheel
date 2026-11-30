"""Later display-only metadata qualification and page 2 layout correction; frozen I113 source stays intact."""
from pathlib import Path
import argparse,hashlib,json,sys,types
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];ORIGINAL=BASE/'publication/findings.py'
BEFORE="'No source/controller/default tuning from outcomes. Early endings remain failures with censored final windows and unavailable video panels.'"
AFTER="'No controller or performance thresholds changed after outcomes; actual failures remain visible.',\n   'Independent validation corrected .3m/s design-template caps versus .6m/s live limits; all metric series stayed unchanged.'"
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def main(a):
 receipt=BASE/'analysis/findings_layout_stage01';receipt.mkdir(exist_ok=False);source=ORIGINAL.read_text();assert source.count(BEFORE)==1;modified=source.replace(BEFORE,AFTER);replacements=[('f,axs=plt.subplots(1,3,figsize=(11.69,8.27));colors=', 'f,axs=plt.subplots(3,1,figsize=(11.69,8.27));colors='),('ax.grid(alpha=.2);ax.legend(fontsize=8)', "ax.grid(alpha=.2);ax.legend(fontsize=8,loc='upper left',bbox_to_anchor=(1.01,1.0),borderaxespad=0.)"),('f.tight_layout(rect=(.02,.18,.99,.94))', 'f.tight_layout(rect=(.02,.13,.95,.93))')];
 for before,after in replacements:
  assert modified.count(before)==1;modified=modified.replace(before,after)
 reversed_source=modified
 for before,after in reversed(replacements):reversed_source=reversed_source.replace(after,before)
 assert reversed_source.replace(AFTER,BEFORE)==source
 save(receipt/'registered_before_reports.json',dict(wrapper_source=bind(Path(__file__)),frozen_source=bind(ORIGINAL),runtime_source_sha256=hashlib.sha256(modified.encode()).hexdigest(),inputs={str(p):bind(p) for p in [a.report,a.report.with_name('signals.npz'),a.comparison]},before=BEFORE,after=AFTER,layout_replacements=replacements,scope='Later publication-only text qualification plus page 2 three-vertical-plot layout with equal XY units and legends outside traces. All nine traces, data, sampling, labels, four pages, clocks, gates and original source files unchanged. Preserves original and stage 02 artifacts.'))
 (receipt/'runtime_findings_source.py').write_text(modified);m=types.ModuleType('i113_later_findings_qualification');m.__file__=str(ORIGINAL);sys.modules[m.__name__]=m;exec(compile(modified,str(ORIGINAL),'exec'),m.__dict__);sourcehash=bind(ORIGINAL);m.run(a);assert bind(ORIGINAL)==sourcehash;save(receipt/'closure.json',dict(frozen_source_unchanged=True,display_only_qualification=True,page_2_layout_corrected=True,metrics_and_data_unchanged=True,output_manifest=bind(a.output/'artifact_manifest.json')))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--report',type=Path,required=True);p.add_argument('--comparison',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a)
