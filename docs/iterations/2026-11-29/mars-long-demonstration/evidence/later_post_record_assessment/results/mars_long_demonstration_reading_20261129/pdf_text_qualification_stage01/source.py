"""Later I114 PDF text clarification only; frozen publisher and metrics untouched."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,sys
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'results/mars_long_demonstration_20261129'
HERE=Path(__file__).resolve().parent
REG=HERE/'pdf_text_qualification_stage01'
OUT=BASE/'publication/findings_stage02'

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True);f.write('\n')
def main():
    REG.mkdir(parents=True,exist_ok=False)
    publisher=BASE/'publication/findings.py';report=BASE/'evaluation/completed_stage01/report.json';comparison=BASE/'verification/comparison_stage01/report.json'
    inputs=[publisher,BASE/'publication/findings_registered_stage01/registration.json',report,report.with_name('signals.npz'),comparison,BASE/'publication/findings_stage01/artifact_manifest.json']
    qualification=dict(selection_after_outcomes=True,scope='Rootrequested explanation-only PDFtext clarification AFTER complete1052.595s physicalrun and7/12applicationresult. Page1 explicitlyshows7/12 andofflinecostmap/A* fixedlegalPolylinepath versus noonline mapfeedback. Page2 title describesactualfullrun, not generic hypotheticalearlycensoring. Same3pages/data/axes/criteria/metrics; originalPDF01/frozenpublisher retained.')
    save(REG/'registered_before_report_reads.json',dict(iteration='I-114',source=bind(Path(__file__)),inputs={str(path.relative_to(ROOT)):bind(path) for path in inputs},qualification=qualification))
    (REG/'source.py').write_bytes(Path(__file__).read_bytes())
    r=json.loads(report.read_text());count=sum(row['passed'] for row in r['performance_checks']);assert count==7 and r['complete_no_physical_failure']
    spec=importlib.util.spec_from_file_location('i114_later_text_publisher',publisher);module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    from matplotlib.figure import Figure
    original_text,original_title,original_save=Figure.text,Figure.suptitle,module.io.save
    seen={'page1':0,'page2':0}
    def text(self,x,y,s,*args,**kwargs):
        if isinstance(s,str) and 'All12 application criteria:' in s:
            assert 'All12 application criteria: False' in s
            s=s.replace('All12 application criteria: False',f'Application checks passed: {count}/12 (full acceptance not met)')
            s=s.replace('No camera/map feedback, new controller or heading helper','Offline geometric costmap/A* + legal Polyline waypoints\nFixed reference; no online map/camera feedback or heading helper')
            seen['page1']+=1
        return original_text(self,x,y,s,*args,**kwargs)
    def title(self,t,*args,**kwargs):
        if t=='All recorded tracking; fixed planned goal windows remain censored after early termination':
            t='Full recorded tracking and goal recovery — complete1052.595s run';seen['page2']+=1
        return original_title(self,t,*args,**kwargs)
    def qualified_save(path,value):
        if Path(path).parent==OUT and Path(path).name in ['registered_before_reports.json','reading.json']:
            value=dict(value,later_text_qualification=qualification,later_source_registration=str((REG/'registered_before_report_reads.json').relative_to(ROOT)),later_source_registration_sha256=bind(REG/'registered_before_report_reads.json')['sha256'])
        return original_save(path,value)
    Figure.text,Figure.suptitle,module.io.save=text,title,qualified_save
    try:module.run(argparse.Namespace(report=report,comparison=comparison,output=OUT))
    finally:Figure.text,Figure.suptitle,module.io.save=original_text,original_title,original_save
    assert seen==dict(page1=1,page2=1)
    unchanged_page3=bind(BASE/'publication/findings_stage01/page_3.png')==bind(OUT/'page_3.png');assert unchanged_page3
    for path in inputs:assert bind(path)==json.loads((REG/'registered_before_report_reads.json').read_text())['inputs'][str(path.relative_to(ROOT))],str(path)
    save(REG/'closure.json',dict(iteration='I-114',passed=True,qualification=qualification,source=bind(Path(__file__)),text_substitutions=seen,page3_source_png_byte_exact=unchanged_page3,final_pdf=bind(OUT/'I114-long-Mars-demonstration.pdf'),no_new_physics=True,no_metric_or_gate_change=True))
    print(str(OUT/'I114-long-Mars-demonstration.pdf'))
if __name__=='__main__':main()
