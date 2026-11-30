"""Later600–630s diagnostic selected AFTER I114 outcomes; frozen source untouched."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,os,subprocess,sys,time,traceback
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'results/mars_long_demonstration_20261129'
HERE=Path(__file__).resolve().parent
PROCESS=HERE/'posthoc_process_stage01'
REG=HERE/'posthoc_diagnostic_stage01'
OUT=BASE/'publication/diagnostic_posthoc_stage01'

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True);f.write('\n')
def render():
    REG.mkdir(parents=True,exist_ok=False)
    plan=dict(iteration='I-114',window_s=[600.,630.],fps=20,speed=1.,expected_frames=601,
        selection_after_outcomes=True,selection_reason='Inspectworstobservedtransientnear607.63–607.80sandlargestspatialdeparture617.8s, not favorablefootage. Rootexplicitlyauthorizedlaterdiagnostic after7/12 result wasknown.',
        not_part_of_original_five_product_plan=True,no_controller_data_metric_gate_or_physics_change=True)
    save(REG/'plan.json',plan)
    inputs=[BASE/'publication/render.py',BASE/'publication/plan.json',BASE/'publication/registered_stage01/registration.json',BASE/'evaluation/completed_stage01/report.json',BASE/'evaluation/completed_stage01/signals.npz',BASE/'verification/comparison_stage01/report.json']
    save(REG/'registered_before_renderer_payloads.json',dict(iteration='I-114',source=bind(Path(__file__)),inputs={str(path.relative_to(ROOT)):bind(path) for path in inputs},plan=bind(REG/'plan.json'),scope='Laterposthoc diagnosticview/sourcebinding BEFORE ownrendererpayloadreads butAFTER outcomes/selection. Usesfrozenrenderer mathematics/physicalgeometry andrawrecords, withonlywindow+banner+qualification injectedinmemory. Originalfiveproducts/registrations/files stayunchanged.'))
    target=REG/'source.py';target.write_bytes(Path(__file__).read_bytes())
    source=BASE/'publication/render.py';spec=importlib.util.spec_from_file_location('i114_later_posthoc_display',source);module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    original_indices,original_compose,original_save=module.frame_indices,module.compose,module.io.save
    import numpy as np
    def indices(terminal,product,settings):
        assert product=='diagnostic';return np.arange(120000,126001,10,dtype=int),1.,20
    def compose(*args,**kwargs):
        from PIL import Image,ImageDraw
        result=Image.fromarray(original_compose(*args,**kwargs));draw=ImageDraw.Draw(result)
        draw.rectangle((0,44,2159,85),fill=(65,17,20))
        draw.text((18,50),'POSTHOC DIAGNOSTIC 600–630s — selected AFTER outcomes to inspect the worst transient; unchanged native baseline',font=module.helper.old.textfont(21),fill='white')
        return np.asarray(result)
    def qualified_save(path,value):
        if Path(path).parent==OUT and Path(path).name in ['registered_before_arrays.json','metadata.json']:
            value=dict(value,later_posthoc_diagnostic=plan,later_source_registration=str((REG/'registered_before_renderer_payloads.json').relative_to(ROOT)),later_source_registration_sha256=bind(REG/'registered_before_renderer_payloads.json')['sha256'])
        return original_save(path,value)
    module.frame_indices,module.compose,module.io.save=indices,compose,qualified_save
    arguments=argparse.Namespace(case=BASE/'campaign/mars_long_N',report=BASE/'evaluation/completed_stage01/report.json',product='diagnostic',output=OUT)
    try:module.render(arguments)
    finally:module.frame_indices,module.compose,module.io.save=original_indices,original_compose,original_save
    metadata=json.loads((OUT/'metadata.json').read_text());assert metadata['video']['frames']==601 and metadata['video']['all_frames_decoded']
    for path in inputs:assert bind(path)==json.loads((REG/'registered_before_renderer_payloads.json').read_text())['inputs'][str(path.relative_to(ROOT))],str(path)
    save(REG/'closure.json',dict(iteration='I-114',passed=True,no_new_physics=True,source=bind(Path(__file__)),output_metadata=bind(OUT/'metadata.json'),scope='Posthoc diagnosticselectedafteroutcomes; not extraexperiment, blindcomparison or partoforiginalfixedfiveproducts.'))
def monitor():
    wait=HERE/'media_processes/normal_windows_stage01/queue_exit.json'
    while not wait.exists():time.sleep(1.)
    code=json.loads(wait.read_text())['actual_observed_exit_code']
    if code:
        save(PROCESS/'not_started.json',dict(reason='Fixednormalqueue failed; stopbeforeposthoc, no automaticretry',dependency=bind(wait),actual_observed_exit_code=code));return code
    command=[str(ROOT/'build/tools/bin/micromamba'),'run','-p',str(ROOT/'build/gazebo-env'),'python',str(Path(__file__).resolve())]
    environment=os.environ.copy()
    for key in ['PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD']:environment.pop(key,None)
    environment['OPENBLAS_NUM_THREADS']='1';environment['OMP_NUM_THREADS']='1'
    save(PROCESS/'registered_before_command.json',dict(command=command,source=bind(Path(__file__)),fixednormalqueue_exit=bind(wait),scope='Atmostmainposter+oneclipGLcontext. Posthocstarts onlyafterallfixednormalclipsclose.'))
    with (PROCESS/'stdout.log').open('xb') as stream:
        child=subprocess.Popen(command,cwd=ROOT,env=environment,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL);save(PROCESS/'child_started.json',dict(pid=child.pid));code=child.wait()
    save(PROCESS/'observed_exit.json',dict(actual_observed_exit_code=code,command=command,utc=datetime.now(timezone.utc).isoformat()));return code
def launch():
    PROCESS.mkdir(parents=True,exist_ok=False)
    command=[sys.executable,str(Path(__file__).resolve()),'--monitor']
    with (PROCESS/'monitor_stdout.log').open('xb') as stream:
        child=subprocess.Popen(command,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    save(PROCESS/'launched.json',dict(pid=child.pid,source=bind(Path(__file__)),command=command,waiting_for='normal_windows_stage01/queue_exit.json',durable_detached=True));print(json.dumps(dict(pid=child.pid,process=str(PROCESS))))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--launch',action='store_true');p.add_argument('--monitor',action='store_true');a=p.parse_args()
    if a.launch:launch()
    elif a.monitor:raise SystemExit(monitor())
    else:render()
