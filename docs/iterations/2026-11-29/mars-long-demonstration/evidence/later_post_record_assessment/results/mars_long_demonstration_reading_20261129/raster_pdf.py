"""Later read-only I114 actual PDFium raster QA, outside frozen experiment source."""
from pathlib import Path
import argparse,hashlib,json,sys
ROOT=Path(__file__).resolve().parents[2]

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True);f.write('\n')
def main(a):
    sys.path.insert(0,str(a.tool.resolve()))
    import pypdfium2 as pdf
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    document=a.pdf.resolve();libraries=list(a.tool.rglob('libpdfium.so'));assert len(libraries)==1
    save(out/'registered_before_pdf_read.json',dict(iteration='I-114',source=bind(Path(__file__)),pdf=bind(document),pdf_path=str(document.relative_to(ROOT)),tool=dict(pypdfium2=str(pdf.PYPDFIUM_INFO),pdfium=str(pdf.PDFIUM_INFO),library=bind(libraries[0]),isolated_path=str(a.tool.resolve())),scale=2.,scope='Later actualclosedPDF rasterization, not directsourcePNGviews or physics. Externaltoolonly, no canonicalprojectenv modification.'))
    doc=pdf.PdfDocument(str(document));assert len(doc)==3;pages=[]
    try:
        for i in range(len(doc)):
            page=doc[i];bitmap=page.render(scale=2.);image=bitmap.to_pil();target=out/f'page_{i+1}.png';image.save(target)
            pages.append(dict(page=i+1,pdf_size_points=list(page.get_size()),raster_pixels=list(image.size),image=bind(target)))
            bitmap.close();page.close()
    finally:doc.close()
    save(out/'report.json',dict(iteration='I-114',passed=True,actual_pdf_rendered=True,source_pngs_used_as_pdf_rasters=False,pages=pages,pdf=bind(document)))
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(str(out))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--pdf',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--tool',type=Path,default=Path('/tmp/i113_pdf_render_tool'));main(p.parse_args())
