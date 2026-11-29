"""Later source-figure QA of the closed I108 reading PDF; no physics or scoring."""
from pathlib import Path
from datetime import datetime,timezone
from unittest.mock import patch
import hashlib,json,runpy,sys
from matplotlib.backends.backend_pdf import PdfPages
BASE=Path(__file__).resolve().parents[1];OUT=BASE/'analysis/reading_qa_stage01'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
OUT.mkdir(exist_ok=False)
inputs=[BASE/'analysis/findings.py',BASE/'evaluation/completed_stage01/report.json',BASE/'verification/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',BASE/'analysis/findings_stage01/I108-belt-handoff-findings.pdf']
registration=dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p):bind(p) for p in inputs},scope='Recreate unchanged generator source figures for PNG QA; original PDF unchanged. This is not original-PDF rasterization.',earlier_raster_QA_setup_failure={'command':'pdftoppm -f 1/2 -singlefile -scale-to 1600 -png ...','exit_code':127,'reason':'pdftoppm not installed'})
(OUT/'registered_before_reports.json').write_text(json.dumps(registration,indent=2)+'\n')
original=PdfPages.savefig;count=[0]
def capture(self,figure=None,**kwargs):
 count[0]+=1;figure.savefig(OUT/f'page_{count[0]}.png',dpi=130);return original(self,figure,**kwargs)
sys.argv=[str(inputs[0]),'--primary',str(inputs[1]),'--independent',str(inputs[2]),'--comparison',str(inputs[3]),'--output',str(OUT/'recreated_reading')]
with patch.object(PdfPages,'savefig',capture):runpy.run_path(str(inputs[0]),run_name='__main__')
assert all(bind(p)==registration['inputs'][str(p)] for p in inputs)
(OUT/'artifact_manifest.json').write_text(json.dumps({str(p.relative_to(OUT)):bind(p) for p in OUT.rglob('*') if p.is_file()},indent=2)+'\n')
print({'source_pages':count[0],'original_inputs_unchanged':True})
