"""I102 fixed media selection only, before new outcome reads."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil
HERE=Path(__file__).resolve().parent
out=HERE/'selection_stage01';out.mkdir(exist_ok=False)
record=dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),new_outcome_arrays_read=False,source=dict(path=str(Path(__file__)),sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
 scenes=dict(full=dict(panels=['N','R','M'],window_s=[0.,45.],speed=2.,fps=20,frames=451,goal_hold_s=[35.,45.]),event=dict(panels=['N','R','M'],window_s=[20.,33.],speed=1.,fps=20,frames=261)),
 paths={arm:f'results/reference_minimum_violation_20261129/campaign/straight_m100_{arm}' for arm in ['N','R','M']},
 telemetry='OriginalR/native/minimaxstatus, alpha, feasibleinterval vsactualprojectedboxtolerance separately; raw/projectednormalizedrequest, actualraw/usedjointrefs, lastphysicalpressure/priorheldinputs, bodytilt/path/speed/fullomega. Fullactualgoalhold35–45 visible.',
 stop='Everyarmusesactualcommand_held_after_row; terminalnewcommandUNHELD. Sameplannedwindows ifearlystop, withblackNO RECORDED DATAafterexactstop/status; never frozen/fabricatedpose.',
 scope='No outcome-selected cuts, noadoption/defaultclaim. Selectiononlynow; laterdisplayimplementation separatelyregistered beforearrays, not falselycalledprephysics.')
(out/'selection.json').write_text(json.dumps(record,indent=2)+'\n');shutil.copy2(Path(__file__),out/'register_selection.py')
print(json.dumps(dict(path=str(out/'selection.json'),sha256=hashlib.sha256((out/'selection.json').read_bytes()).hexdigest())))
