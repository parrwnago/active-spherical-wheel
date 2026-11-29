"""I109 exploratory recovery-band audit after common wheel-centre exit station.

No new acceptance gate, controller change, physics or impact-latency claim.
Definitions/source registered before this audit reads any case signal arrays.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil
import numpy as np
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];REG=BASE/'analysis/recovery_registered_stage01/registration.json'
DEFINITION=dict(iteration='I-109 exploratory post-design recovery audit',station_world_x_m=.95,station='First sampled wheelcentreforwardcrossingd=.95m fromfrozenprimaryreport. Flatusescommonvirtualstation; ramp/bankcentreexitneednotlastphysicalcontact.',band=dict(geometric_distance_m=.02,timed_velocity_residual_m_s=.02,native_up_error_deg=2.,absolute_tilt_deg=15.),dwell_s=2.,control_dt_s=.005,subsequent_exits='Allsubsequentoutofbandrunsafterfirstdwellconfirmation,includingone-sampleexits; reportdurationandexposure, rightcensoratend. No newexitdurationthreshold.',already_good='Alreadyinbandatstation getsentryatstation, NOTzerophysicaldisturbancereactionlatency.',persistent_entry='Lasttruebandrunendingatdataendandobservedforatleast2s; notindefinitefutureguarantee.',along_position='Signedalongclockpositionlagreportedseparately; motionbanddoesnotguaranteecaughtuptotimedposition.',acceptance='Exploratorydescriptiveonly; original12performancecriteriaunchanged. No outcome-selectedcases orphysicstrials.')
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
 REG.parent.mkdir(exist_ok=False);write(REG,dict(utc=datetime.now(timezone.utc).isoformat(),definition=DEFINITION,source=bind(Path(__file__)),application_definitions=bind(BASE/'evaluation/definitions.json'),new_case_arrays_opened=False,planned_closed_inputs=['evaluation/completed_stage01/report.json','evaluation/completed_stage01/signals.npz']));shutil.copy2(Path(__file__),REG.parent/'recovery.py')
def runs(mask):
 edge=np.diff(np.r_[False,mask,False].astype(int));return list(zip(np.flatnonzero(edge==1),np.flatnonzero(edge==-1)))
def reduce(t,s,start,definition):
 if start is None:return dict(station_reached=False,censored_reason='No centreexitstationcrossing',first_2s_entry_s=None,first_confirmation_s=None,later_exit_intervals=[],persistent_observed_entry_s=None)
 i=int(np.argmin(abs(t-start)));assert abs(t[i]-start)<1e-8;c=definition['band'];good=(s['geometric_error_m']<=c['geometric_distance_m'])&(s['timed_velocity_residual_m_s']<=c['timed_velocity_residual_m_s'])&(s['native_up_error_deg']<=c['native_up_error_deg'])&(s['absolute_tilt_deg']<=c['absolute_tilt_deg']);local=good[i:];span=runs(local);qualified=[(a,b) for a,b in span if t[i+b-1]-t[i+a]>=definition['dwell_s']-1e-8];entry=confirm=None;later=[]
 if qualified:
  a,b=qualified[0];entry=float(t[i+a]);confirm=float(entry+definition['dwell_s']);j=int(np.searchsorted(t,confirm-1e-8));after=~good[j:]
  for a,b in runs(after):later.append(dict(first_sample_s=float(t[j+a]),last_sample_s=float(t[j+b-1]),span_s=float(t[j+b-1]-t[j+a]),sampled_exposure_s=float(np.minimum(np.r_[np.diff(t),0.][j+a:j+b],.005).sum()),right_censored=bool(j+b==len(t))))
 persistent=None
 if span:
  a,b=span[-1]
  if i+b==len(t) and t[i+b-1]-t[i+a]>=definition['dwell_s']-1e-8:persistent=float(t[i+a])
 lag=s['signed_along_clock_m'][i:];j=None if entry is None else int(np.argmin(abs(t-entry)))
 return dict(station_reached=True,station_time_s=float(start),already_in_band_at_station=bool(good[i]),first_2s_entry_s=entry,first_confirmation_s=confirm,elapsed_clock_from_centre_station_to_band_entry_s=None if entry is None else entry-start,later_exit_intervals=later,later_exit_count=len(later),persistent_observed_entry_s=persistent,observed_end_s=float(t[-1]),censored_reason=None if entry is not None else 'No observed2sbanddwellbeforeend',signed_along_clock_at_band_entry_m=None if j is None else float(s['signed_along_clock_m'][j]),after_station_signed_along_min_m=float(lag.min()),after_station_signed_along_max_m=float(lag.max()),after_station_abs_along_peak_m=float(np.max(abs(lag))))
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--report',type=Path);ap.add_argument('--signals',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args()
 if a.register:register();return
 reg=json.loads(REG.read_text());assert reg['definition']==DEFINITION and bind(Path(__file__))==reg['source'];a.output.mkdir(exist_ok=False);write(a.output/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p):bind(p) for p in [a.report,a.signals]}));report=json.loads(a.report.read_text());cases={}
 with np.load(a.signals,allow_pickle=False) as z:
  for job,row in report['cases'].items():
   crossings=row['spatial']['wheelcentre_crossings'];station=next(x for x in crossings if x['marker_x_m']==.95)['first_forward_crossing_sample_s'];keys=['geometric_error_m','timed_velocity_residual_m_s','native_up_error_deg','absolute_tilt_deg','signed_along_clock_m'];s={k:z[job+'__'+k] for k in keys};cases[job]=reduce(z[job+'__time_s'],s,station,DEFINITION)
 write(a.output/'report.json',dict(definition=DEFINITION,cases=cases,no_acceptance_gate_changed=True,no_new_physics=True));write(a.output/'artifact_manifest.json',{p.name:bind(p) for p in a.output.iterdir() if p.is_file()});print(json.dumps(clean(cases)))
if __name__=='__main__':main()
