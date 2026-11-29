"""I103 fixed goal comparison selection; later renderer separately registered."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,shutil
HERE=Path(__file__).resolve().parent;out=HERE/'selection_stage01';out.mkdir(exist_ok=False)
record=dict(iteration='I-103',utc=datetime.now(timezone.utc).isoformat(),new_J_outcome_arrays_read=False,selection=dict(panels=['N','H','J'],physical_window_s=[120.,133.],speed=1.,fps=20,frames=261,source_pose_spacing_s=.05,goal_hold_s=[123.,133.]),
 sources=dict(selection_code=dict(path=str(Path(__file__)),sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())),
 paths=dict(N='results/gap_coordinated_recovery_20261129/campaign/eight_p090_N',H='results/gap_coordinated_recovery_20261129/campaign/eight_p090_H',J='results/goal_balance_release_20261129/campaign/eight_p090_J'),
 telemetry='Jrelease/tau/controlnormalactive, raw native vscontrolnormal/target separation, holdingdelta/goalerror/XY/fullangularspeed, lastphysicalpressure/priorheldcommands. N/HreusedsealedI99states explicitly labelled reused, not newexperiments.',
 timing='Exactlyrecordedsourceposes, perarmactualheldflag;133snewcommandsUNHELD. Actualplannedgoalhold123–133. PartialstopblackNO RECORDED DATA afteractualstoptime/status; no frozen/fabricatedrecovery.',
 scope='SelectiononlyfrozenbeforeJoutcomereads; eventualrendererimplementation separatelyregistered with honest timing, no prephysicsclaimwithouttimestamps. No outcome-selectedcuts or adoption/defaultclaim.')
(out/'selection.json').write_text(json.dumps(record,indent=2)+'\n');shutil.copy2(Path(__file__),out/'register_selection.py')
print(json.dumps(dict(path=str(out/'selection.json'),sha256=hashlib.sha256((out/'selection.json').read_bytes()).hexdigest())))
