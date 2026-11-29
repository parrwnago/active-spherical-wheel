"""Later I109 descriptive N/S0 divergence and moving-peak contact scope.
No causal percentages, new controller, acceptance gate or physics.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil
import numpy as np
BASE=Path(__file__).resolve().parents[1];REG=BASE/'analysis/cause_scope_registered_stage01/registration.json'
DEFINITION=dict(iteration='I-109 exploratory cause-scope audit',maps=['flat','ramp','bank'],variants=['N','S0'],moving_half_open_s=[1.,22.5],differences=['exact_applied','exact_qpos','exact_qvel'],method='Firstmatcheddirectnumericdifferenceandfirstbyte/dtype/shape-bitdifference, amplituderecorded. Stateattprecedesnewcommandatt. No interpolation/timewarping.',peak='Firstmaximum ofabs signedcrossandtimederror insidefixedmovingclock, usingclosedprimarysignals. Recordactualandinferredpressurefamily,loads,shaft,bothbeltsandposition.',qualification='ONLYbeltBoutputshaped. AfamilypeakbeforeobservedB/physicalhistorydivergencecannotbeinterpretedasfailureofspeedmatchingallbelts. Temporalorderdoesnotproveuniquephysicalcause; tinyfloatdifferencesaredisclosedwithmagnitudes.',scope='Laterpost-designexploratoryanalysisafterclosedpairsummaryknowledge; beforeowncasearrayreads. Allmapsincluded; no newacceptancegate.')
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def write(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2);f.write('\n')
def register():
 REG.parent.mkdir(exist_ok=False);write(REG,dict(utc=datetime.now(timezone.utc).isoformat(),definition=DEFINITION,source=bind(Path(__file__)),application_definitions=bind(BASE/'evaluation/definitions.json'),new_audit_case_arrays_read=False));shutil.copy2(Path(__file__),REG.parent/'cause_scope.py')
def firstdiff(t,a,b):
 assert a.shape==b.shape and a.dtype==b.dtype;different=np.asarray(a!=b)
 while different.ndim>1:different=different.any(axis=-1)
 numeric=np.flatnonzero(different);bits=np.any(np.ascontiguousarray(a).view(np.uint8).reshape(len(t),-1)!=np.ascontiguousarray(b).view(np.uint8).reshape(len(t),-1),axis=1);ids=np.flatnonzero(bits)
 def row(ix):
  if ix is None:return None
  return dict(time_s=float(t[ix]),row=int(ix),maximum_absolute_difference=float(np.max(abs(a[ix]-b[ix]))),N=a[ix],S0=b[ix])
 return dict(first_numeric=row(int(numeric[0]) if len(numeric) else None),first_bitwise=row(int(ids[0]) if len(ids) else None))
def family(loads):return ['shell_A_or_rim','shell_B_or_rim','belt_A','belt_B'][int(np.argmax(loads))] if sum(loads)>.001 else 'none'
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--campaign',type=Path);ap.add_argument('--signals',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args()
 if a.register:register();return
 reg=json.loads(REG.read_text());assert reg['definition']==DEFINITION and reg['source']==bind(Path(__file__));a.output.mkdir(exist_ok=False);paths={f'{t}_{v}':a.campaign/f'{t}_{v}/precision.npz' for t in DEFINITION['maps'] for v in DEFINITION['variants']};write(a.output/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p):bind(p) for p in [a.signals,*paths.values()]}));raw={}
 for job,p in paths.items():
  with np.load(p,allow_pickle=False) as z:raw[job]={k:z[k].copy() for k in z.files}
 results={}
 with np.load(a.signals,allow_pickle=False) as z:
  for terrain in DEFINITION['maps']:
   N,S=raw[terrain+'_N'],raw[terrain+'_S0'];n=min(len(N['time_s']),len(S['time_s']));t=N['time_s'][:n];assert np.array_equal(t,S['time_s'][:n]);diff={k:firstdiff(t,N[k][:n],S[k][:n]) for k in DEFINITION['differences']};diff['belt_B_applied']=firstdiff(t,N['exact_applied'][:n,4],S['exact_applied'][:n,4]);q=[diff[k]['first_numeric']['time_s'] for k in ['exact_qpos','exact_qvel'] if diff[k]['first_numeric'] is not None];first_physical=min(q) if q else None;peaks={}
   for variant in DEFINITION['variants']:
    job=f'{terrain}_{variant}';p=raw[job];tt=p['time_s'];m=(tt>=1.-1e-8)&(tt<22.5-1e-8);ids=np.flatnonzero(m);arm={}
    for key in ['abs_signed_cross_m','timed_error_m']:
     values=z[job+'__'+key];i=int(ids[np.argmax(values[ids])]) if len(ids) else None
     if i is None:arm[key]=dict(observed=False);continue
     arm[key]=dict(observed=True,time_s=float(tt[i]),value_m=float(values[i]),before_first_observed_physical_numeric_divergence=None if first_physical is None else bool(tt[i]<first_physical-1e-8),no_physical_difference_observed_on_common_record=first_physical is None,actual_support_family=family(p['truth_patch_loads_N'][i]),inferred_support_family=family(p['exact_estimated_support_loads_N'][i]),truth_loads_N=p['truth_patch_loads_N'][i],inferred_loads_N=p['exact_estimated_support_loads_N'][i],shaft_rad=float(p['exact_qpos'][i,7]),position_xyz_m=p['exact_qpos'][i,:3],new_belt_A_B_m_s=p['exact_applied'][i,3:],previous_belt_A_B_m_s=p['exact_previous_applied'][i,3:],state_before_new_command=True)
    peaks[variant]=arm
   results[terrain]=dict(common_record_end_s=float(t[-1]),first_differences=diff,first_physical_numeric_divergence_s=first_physical,moving_peaks=peaks)
 write(a.output/'report.json',dict(definition=DEFINITION,maps=results,no_new_gate_or_physics=True));write(a.output/'artifact_manifest.json',{p.name:bind(p) for p in a.output.iterdir() if p.is_file()});print(json.dumps(clean({t:dict(firstphysical=x['first_physical_numeric_divergence_s'],peaks={v:{k:(p['time_s'],p['actual_support_family']) for k,p in a.items() if p.get('observed')} for v,a in x['moving_peaks'].items()}) for t,x in results.items()})))
if __name__=='__main__':main()
