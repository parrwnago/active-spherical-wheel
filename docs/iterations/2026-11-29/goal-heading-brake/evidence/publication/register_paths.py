"""I104 path-only selection correction before K physics/outcome reads."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
old=ROOT/'results/goal_spin_brake_20261129/publication/selection_stage01/selection.json'
out=HERE/'selection_stage02';out.mkdir(exist_ok=False);x=json.loads(old.read_text());x.update(utc=datetime.now(timezone.utc).isoformat(),new_K_outcome_arrays_read=False,earlier_selection=dict(path=str(old.relative_to(ROOT)),sha256=hashlib.sha256(old.read_bytes()).hexdigest()),correction='Path-only: root/runner actual resultroot goal_heading_brake_20261129 replaces assumed goal_spin_brake_20261129. Cuts/panels/frames/telemetry/stop rules unchanged; no Kphysics yet.');x['paths']['K']='results/goal_heading_brake_20261129/campaign/eight_p090_K'
(out/'selection.json').write_text(json.dumps(x,indent=2)+'\n');shutil.copy2(old,out/'earlier_wrong_path_selection.json');shutil.copy2(Path(__file__),out/'register_paths.py');print(json.dumps(dict(path=str(out/'selection.json'),sha256=hashlib.sha256((out/'selection.json').read_bytes()).hexdigest())))
