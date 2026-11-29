"""Preregistered diagnostic only: inferred-free helper vs same-state pressure.
Pressure is last solve BEFORE the newly emitted command, not force causality.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'free_shell_pressure_registered_stage01/registration.json'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2);f.write('\n')
def register():
 REG.parent.mkdir(exist_ok=False);save(REG,dict(iteration='I-105 diagnostic',utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),new_L_arrays_read=False,rule='Only nonzero extra-heading shell commands, held rows only for exposure. A shell is pressure-loaded if its last-solve normal load >5%of same-state total true normal pressure. Also report anypositivepressure rows separately. Fivepercent copies inferred eligibility rule, not tuned to outcomes.',scope='Simulatortruth diagnostic-only, no policy/gate change. State precedes newcommand; last1ms pressure notaverage or future loading, noforcecausalshare.'));shutil.copy2(Path(__file__),REG.parent/'free_shell_pressure.py')
def run(a):
 assert json.loads(REG.read_text())['source']==bind(Path(__file__));a.candidate=a.candidate.resolve();out=a.output;out.mkdir(exist_ok=False);p=a.candidate/'child/campaign/runs/eight_p090_N/precision.npz';f=a.candidate/'feature_rows.jsonl';save(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(x.relative_to(ROOT)):bind(x) for x in [p,f]}))
 with np.load(p,allow_pickle=False) as z:t=z['time_s'].copy();pressure=z['truth_patch_loads_N'].copy();held=z['command_held_after_row'].copy()
 command=np.zeros((len(t),2));indices=[]
 for i,line in enumerate(f.open()):
  row=json.loads(line);command[i]=np.asarray(row['feature']['goal_heading_command'])[1:3];indices.append(row['feature']['goal_brake']['free_shell_indices'])
 assert i+1==len(t);active=command!=0;positive=pressure[:,:2]>0;loaded=pressure[:,:2]>.05*np.maximum(pressure.sum(axis=1),0)[:,None];mismatch=active&loaded;dt=np.r_[np.diff(t),0.];records=[]
 for shell in range(2):
  mask=mismatch[:,shell];h=mask&held;ids=np.flatnonzero(mask);records.append(dict(shell='AB'[shell],commanded_nonzero_rows=int(active[:,shell].sum()),same_state_pressure_loaded_rows=int(mask.sum()),same_state_anypositive_rows=int((active[:,shell]&positive[:,shell]).sum()),sampled_held_exposure_s=float(dt[h].sum()),first_s=None if not len(ids) else float(t[ids[0]]),last_s=None if not len(ids) else float(t[ids[-1]]),maximum_same_state_pressure_N=float(np.max(pressure[mask,shell])) if mask.any() else 0.,maximum_helper_torque_Nm=float(np.max(abs(command[mask,shell]))) if mask.any() else 0.))
 save(out/'report.json',dict(iteration='I-105 diagnostic',rows=len(t),shells=records,qualification='Same-state last-solve pressure before newly emitted input; row/exposure summary only. Does not show that shell stayed loaded during next hold or establish exact physical cause. Zero normal samples remain sampled zeros, not proof of absence of tangential forces. No pairedH/Kgoal1ms comparison.'));save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(records))
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('--register',action='store_true');ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
