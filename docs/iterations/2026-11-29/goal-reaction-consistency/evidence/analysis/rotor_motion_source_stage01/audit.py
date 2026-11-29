"""Posthoc actual rotor motion; platform settling is not all-joint rest."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib
import numpy as np
ROOT=Path(__file__).resolve().parents[4];BASE=Path(__file__).resolve().parents[2]
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def main():
 p=argparse.ArgumentParser();p.add_argument('--candidate',type=Path,required=True);a=p.parse_args();outer=a.candidate.resolve();out=BASE/'analysis/rotor_motion_stage01';out.mkdir(exist_ok=False)
 paths=[outer/'child/campaign/runs/eight_p090_N/precision.npz',outer/'outcome.json',outer.parent/'outputs_sealed.json']
 save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths},scope='Posthoc recorded shaft/shell angular rates: full and fixedgoalwindow123.25–133 extrema plusendstate; platform3Dnorm shown separately. No acceptance rule or controller change.'))
 with np.load(paths[0],allow_pickle=False) as z:t=z['time_s'].copy();qvel=z['exact_qvel'].copy()
 goal=(t>=123.25-1e-8)&(t<=133+1e-8);full=np.ones(len(t),bool);windows={}
 for name,m in [('full',full),('goal',goal)]:
  windows[name]=dict(samples=int(m.sum()),shaft_shellA_shellB_abs_peak_rad_s=None if not m.any() else np.max(abs(qvel[m,6:9]),axis=0).tolist(),platform_total_angular_speed_peak_rad_s=None if not m.any() else float(np.max(np.linalg.norm(qvel[m,3:6],axis=1))))
 report=dict(iteration='I-105 posthoc rotor motion',rows=len(t),final_state_s=float(t[-1]),windows=windows,final_shaft_shellA_shellB_rate_rad_s=qvel[-1,6:9].tolist(),final_platform_total_angular_speed_rad_s=float(np.linalg.norm(qvel[-1,3:6])),qualification='Motor-joint angular rates and platform angular norm are different DOFs. A platform canmeetthefixedsettlingcriterion whileanunloadedshellkeepsturning. No shellspeed/momentum governor or all-DOFrestclaim; no newacceptancecriterion. Finalnewinputisunheldbutrecordedjointvelocitiesareactualterminalstate.')
 save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(report))
if __name__=='__main__':main()
