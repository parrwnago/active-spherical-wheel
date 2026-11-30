"""Actual final-PDF raster inspection, isolated PDFium tool outside project runtime."""
from pathlib import Path
import sys,json,hashlib
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];TOOL=Path('/tmp/i113_pdf_render_tool');sys.path.insert(0,str(TOOL));import pypdfium2 as pdf
out=BASE/'publication/pdf_raster_stage02';out.mkdir(exist_ok=False);document=BASE/'publication/findings_stage03/I113-baseline-trajectory-demonstrations.pdf';libraries=list(TOOL.rglob('libpdfium.so'));assert len(libraries)==1

def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
save(out/'registered_before_pdf_read.json',dict(source=bind(Path(__file__)),pdf=bind(document),pdf_path=str(document.relative_to(ROOT)),tool=dict(pypdfium2=str(pdf.PYPDFIUM_INFO),pdfium=str(pdf.PDFIUM_INFO),binary=bind(libraries[0]),isolated_path=str(TOOL),reproduction_install='.venv/bin/python -m pip install --target /tmp/i113_pdf_render_tool pypdfium2==5.15.2'),scale=2.,scope='ActualclosedPDF rasterization, separatefromdirectsourcePNG previews. No PDF/source/model/metric changes. Toolinstalledonlyintemporarytarget, not projectorGazebo environments.'))
doc=pdf.PdfDocument(str(document));assert len(doc)==4;pages=[]
try:
 for i in range(len(doc)):
  page=doc[i];bitmap=page.render(scale=2.);image=bitmap.to_pil();path=out/f'page_{i+1}.png';image.save(path);pages.append(dict(page=i+1,pdf_size_points=list(page.get_size()),raster_pixels=list(image.size),image=bind(path)));bitmap.close();page.close()
finally:doc.close()
save(out/'report.json',dict(passed=True,pages=pages,actual_pdf_rendered=True,source_pngs_used_as_pdf_rasters=False,pdf=bind(document)));save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(out)
