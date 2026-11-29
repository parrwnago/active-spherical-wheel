"""Freeze the I112 producer; no input NPZ payload or integration is read/run."""
from pathlib import Path
from datetime import datetime,timezone
import importlib.util,json,shutil,sys
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('_i112_registration_subject',HERE/'run_predictions.py');r=importlib.util.module_from_spec(s);sys.modules[s.name]=r;s.loader.exec_module(r)
def main():
 out=HERE/'registered_stage02';out.mkdir(exist_ok=False)
 settings=HERE/'settings.json'
 if not settings.exists():r.save(settings,r.SETTINGS)
 if json.loads(settings.read_text())!=r.SETTINGS:raise ValueError('Settings differ from exact source')
 sources=r.source_binding();inputs=r.input_binding()
 receipt=dict(iteration='I-112',utc=datetime.now(timezone.utc).isoformat(),prediction_settings=r.SETTINGS,source_sha256=sources,input_sha256=inputs,
    prior_known_outcomes='Input trajectories I109 and negative I90 are known; no new I112 prediction outcome payload has been read/generated.',
    primary_information='Start-only state/inferred plane/load/friction and calibration under prior actual command. Future actual5ms command sequence is retrospective prescribed input, not online prediction.',
    integration_semantics='Unchanged original EstimatedPlanePredictor.transition; resets own predicted-state integration/warmstart every5ms; no future measured state/estimate/plane reset.',
    source_engine='Existing Gazebo Harmonic/DART native I109 flat/bank recordings; no new Gazebo episode.',
    private_engine='MuJoCo with unchanged clipped-plane predictor,3mm/20fititerations',
    no_planner_or_controller_implementation=True)
 for name,digest in sources.items():
  p=out/'source'/name;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,p);assert r.sha(p)==digest
 r.save(out/'registration.json',receipt)
 print(json.dumps(dict(path=str(out/'registration.json'),sha256=r.sha(out/'registration.json'),sources=len(sources),inputs=len(inputs),NPZ_payloads_opened=False,private_integrations=0)))
if __name__=='__main__':main()
