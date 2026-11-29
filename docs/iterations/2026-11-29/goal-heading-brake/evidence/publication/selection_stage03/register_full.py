"""Prospective I104 full-route addition plus corrected actual K result path."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];old=HERE/'selection_stage02/selection.json';out=HERE/'selection_stage03';out.mkdir(exist_ok=False)
x=json.loads(old.read_text());x.update(utc=datetime.now(timezone.utc).isoformat(),new_K_arrays_read=False,earlier_selection=dict(path=str(old.relative_to(ROOT)),sha256=hashlib.sha256(old.read_bytes()).hexdigest()),amendment='Root prospectively adds full nativeN/K0–1332x BEFORE anyvalidKphysics/outcomes; keep H/J/K120–1331x unchanged. CorrectactualKpath campaign_stage02 after zero-physics setupfailure, no newtrial count. No outcome-selectedcuts.')
x['paths'].update(N='results/gap_coordinated_recovery_20261129/campaign/eight_p090_N',K='results/goal_heading_brake_20261129/campaign_stage02/eight_p090_K');x['scenes']=dict(goal=dict(panels=['H','J','K'],window_s=[120.,133.],speed=1.,fps=20,frames=261),full=dict(panels=['N','K'],window_s=[0.,133.],speed=2.,fps=20,frames=1331));x['reused']='N/H/J reused sealed episodes explicitlylabelled, only Knew; K=exactH+goalbrake, noJrelease.'
(out/'selection.json').write_text(json.dumps(x,indent=2)+'\n');shutil.copy2(Path(__file__),out/'register_full.py');print(hashlib.sha256((out/'selection.json').read_bytes()).hexdigest())
