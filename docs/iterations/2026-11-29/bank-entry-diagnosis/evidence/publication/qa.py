"""Structural PDF and direct-source PNG QA; explicitly not PDF raster QA."""
from pathlib import Path
import hashlib,json,re,shutil
from PIL import Image
BASE=Path(__file__).resolve().parents[1];HERE=Path(__file__).resolve().parent;out=HERE/'qa_stage01';out.mkdir(exist_ok=False);stage=HERE/'findings_stage02'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
inputs=[Path(__file__),HERE/'findings.py',stage/'registered_before_reports.json',stage/'artifact_manifest.json',stage/'reading.json',stage/'I110-bank-entry-diagnosis.pdf',stage/'aligned_bank_diagnostic.pdf',stage/'aligned_bank_diagnostic.png']+[stage/f'page_{i}.png' for i in range(1,5)]
save(out/'registered_before_qa.json',dict(scope='Structural PDF object/page checks, image decoding/hash checks, manual direct-source PNG review. Not PDF rasterization.',files={str(p):bind(p) for p in inputs}))
r=json.loads((stage/'registered_before_reports.json').read_text());source_key=str((HERE/'findings.py').relative_to(Path(__file__).resolve().parents[3]));assert bind(HERE/'findings.py')==r['files'][source_key]
manifest=json.loads((stage/'artifact_manifest.json').read_text())['files']
for name,expected in manifest.items():assert bind(stage/name)==expected,name
pdfs={}
for name,expected in [('I110-bank-entry-diagnosis.pdf',4),('aligned_bank_diagnostic.pdf',1)]:
 p=stage/name;b=p.read_bytes();count=len(re.findall(rb'/Type\s*/Page\b',b));assert b.startswith(b'%PDF-') and b.rstrip().endswith(b'%%EOF') and count==expected
 pdfs[name]=dict(structural_pages=count,bytes=len(b),header_and_EOF_valid=True,rasterization_checked=False)
images={}
for p in [stage/f'page_{i}.png' for i in range(1,5)]+[stage/'aligned_bank_diagnostic.png']:
 with Image.open(p) as im:
  im.load();assert im.width>1500 and im.height>1000
  images[p.name]=dict(size=list(im.size),decoded=True,source_figure_preview=True)
shutil.copy2(HERE/'findings.py',out/'successful_findings_source.py')
save(out/'report.json',dict(passed=True,pdfs=pdfs,images=images,manual_review='All4sourcePNGpages inspected: axes/legend/units/captions legible, fixed5–13s windows and7/8.72s markers present; no observed cropping. PNGs derive directly from figures, not renderedPDFs.',qualifications=['No PDF renderer installed; structural PDF checks do not replace rasterized-PDF visual QA.','Failed stage01 source/receipt retained; corrected stage02 is the completedreadingartifact.','No physics or controllerchanges.'],source_matches_stage02_registration=True,closed_manifest_hashes_valid=True))
save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(out/'report.json')
