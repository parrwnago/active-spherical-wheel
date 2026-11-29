"""Posthoc state-rate reading aid; no new gate or dynamics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--candidate',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();p=a.candidate.resolve()/'child/campaign/runs/eight_p090_N/precision.npz';out=a.output;out.mkdir(exist_ok=False)
 reg=dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),input=dict(path=str(p.relative_to(ROOT)),**bind(p)),timing='Posthoc afterclosedprimary/independent and known finalrotorspin; before this direct rate reduction. No new gates, thresholds, physics or parameter tuning.',definitions='State norm qvel3:6 is PLATFORM3D angular speed; qvel6/7/8 are material shaft/shellA/shellB relativejoint rates. Full0–133 andgoal123–133 peaks and finalstate, including physical terminalstate. No allDOFs-at-rest criterion or rotor governor introduced.')
 (out/'registered_before_arrays.json').write_text(json.dumps(reg,indent=2)+'\n');shutil.copy2(Path(__file__),out/'rotor_motion.py')
 with np.load(p,allow_pickle=False) as z:t=z['time_s'].copy();rates=z['exact_qvel'].copy()
 result=dict(platform_final_3D_angular_speed_rad_s=float(np.linalg.norm(rates[-1,3:6])),joint_rates_rad_s={},qualification='The platform may settle while free rotors retain angular momentum. No motor-speed/momentum limits or restart/handover validation are supplied. This is a physical state reading, not a command interval or hardware test.')
 for label,index in [('shaft',6),('shell_A',7),('shell_B',8)]:
  data={}
  for window,lo in [('full',0.),('goal',123.)]:
   ids=np.flatnonzero(t>=lo-1e-8);j=ids[np.argmax(abs(rates[ids,index]))];data[window]=dict(peak_abs=float(abs(rates[j,index])),signed_peak=float(rates[j,index]),peak_time_s=float(t[j]))
  data['final']=float(rates[-1,index]);result['joint_rates_rad_s'][label]=data
 (out/'report.json').write_text(json.dumps(result,indent=2)+'\n');(out/'artifact_manifest.json').write_text(json.dumps({p.name:bind(p) for p in out.iterdir() if p.is_file()},indent=2)+'\n');print(json.dumps(result))
if __name__=='__main__':main()
