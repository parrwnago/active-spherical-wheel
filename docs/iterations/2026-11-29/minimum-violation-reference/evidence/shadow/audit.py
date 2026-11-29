"""I102 saved-R minimax merit and independent LP validation; no new physics."""
from pathlib import Path
from datetime import datetime,timezone
import importlib.util,json,hashlib,csv,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
OLD=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/straight_m100_R'
PREC=OLD/'child/campaign/runs/straight_m100_N/precision.npz';FEATURE=OLD/'feature_rows.jsonl'
MIN=BASE/'feature/minimax.py';ORIGINAL=ROOT/'src/spherical_wheel/reference_effort.py'
def mod(p,name):
 spec=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(spec);import sys;sys.modules[name]=m;spec.loader.exec_module(m);return m
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return x.tolist()
 if isinstance(x,np.generic):return x.item()
 return x
def save(p,x):
 with p.open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def lp(base,direction,cap):
 from scipy.optimize import linprog
 intercept=np.r_[base/cap,-base/cap];slope=np.r_[direction/cap,-direction/cap]
 result=linprog([0.,1.],A_ub=np.c_[slope,-np.ones(10)],b_ub=-intercept,bounds=[(0.,1.),(0.,None)],method='highs')
 assert result.success,result.message
 return float(result.fun)
def main():
 out=HERE/'completed_stage01';out.mkdir(exist_ok=False);sources=[Path(__file__),MIN,ORIGINAL]
 save(out/'registered_before_arrays.json',dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):bind(p) for p in sources},inputs={str(p.relative_to(ROOT)):bind(p) for p in [PREC,FEATURE]},selected_window_s=[0.,45.],definitions=dict(objective='min_alpha in[0,1] max_i abs(base_i+alpha*direction_i)/bounds_i; largest minimizer',source_state='OldI95Rstateonly, not newtrajectory',feasible_branch='Original interval +20scaleunits/s recovery formula, carrying shadowfallbackscale forward',fallback='Only noneintervalbranch changes; retains infeasible classification and physicalclipping',validation='Independent scipyHiGHS epigraphLP for every oldRinfeasiblerow plus32fixedseed syntheticcases; absolute1e−8objective agreement; no controllerparametersearch',tiny_merit_diagnostic='Report no-intervalαchanges with objectiveimprovement<=1e−10; diagnostic only, not an acceptance threshold or policy modification.'),new_physics=False,new_controller_runs=False))
 mm=mod(MIN,'i102_pure_minimax');old=mod(ORIGINAL,'i102_old_limiter_math')
 rng=np.random.default_rng(10102);synthetic=[]
 for i in range(32):
  cap=np.array([1.5,.6,.6,.6,.6]);b=rng.normal(size=5)*2*cap;d=rng.normal(size=5)*2*cap;a,g=mm.minimax_scale(b,d,cap);other=lp(b,d,cap);assert abs(g['selected_normalized_peak']-other)<1e-8;synthetic.append(abs(g['selected_normalized_peak']-other))
 with np.load(PREC,allow_pickle=False) as z:t=z['time_s'].copy()
 previous=1.;last=None;rows=[];fallback=[];feasiblechanged=0;maxlp=0.;maxworse=0.;scalesdiff=[]
 with FEATURE.open() as f:
  for i,line in enumerate(f):
   feature=json.loads(line)['feature'];r=np.asarray(feature['native_joint_reference_rad_s']);B=np.asarray(feature['gain_reference_columns']);u=np.asarray(feature['native_presync_command']);cap=np.asarray(feature['physical_input_bounds']);direction=B@r;base=u-direction;interval=old.feasible_scale_interval(base,direction,cap,1e-12);assert (interval is not None)==feature['feasible_scalar_exists'];elapsed=.005 if last is None else float(t[i]-last)
   if interval is None:
    alpha,g=mm.minimax_scale(base,direction,cap);value=lp(base,direction,cap);maxlp=max(maxlp,abs(value-g['selected_normalized_peak']));assert abs(value-g['selected_normalized_peak'])<1e-8
    native_peak=float(np.max(abs(u/cap)));peak=float(np.max(abs((base+alpha*direction)/cap)));maxworse=max(maxworse,peak-native_peak);assert peak<=native_peak+1e-11
    item=dict(time_s=t[i],alpha=alpha,old_alpha=feature['scale'],old_native_peak=native_peak,minimax_peak=peak,peak_reduction=native_peak-peak,native_joint_ref=r,reference_command=direction,base_command=base,native_command=u,minimax_command=base+alpha*direction,raw_ref_abs_max=float(np.max(abs(r))),numerical_tie_count=g['numerical_tie_count'])
    fallback.append(item)
   else:
    alpha=float(min(interval[1],min(1.,previous+20.*elapsed)))
    if alpha<interval[0]:alpha=float(interval[0])
    alpha=float(np.clip(alpha,0,1));g=None
    if abs(alpha-feature['scale'])>1e-12:feasiblechanged+=1
   peak=float(np.max(abs((base+alpha*direction)/cap)));oldpeak=float(np.max(abs(np.asarray(feature['projected_presync_command'])/cap)))
   rows.append(dict(time_s=float(t[i]),old_interval_exists=interval is not None,old_alpha=float(feature['scale']),shadow_alpha=alpha,old_projected_peak=oldpeak,shadow_peak=peak,raw_ref_abs_max=float(np.max(abs(r)))))
   if alpha!=feature['scale']:scalesdiff.append(i)
   previous=alpha;last=float(t[i])
 assert len(rows)==len(t)==9001
 merit=[x for x in fallback if x['peak_reduction']>1e-10];tiny=[x for x in fallback if x['alpha']!=1. and x['peak_reduction']<=1e-10]
 report=dict(iteration='I-102 saved-R shadow only',rows=len(rows),no_feasible_scalar_rows=len(fallback),minimax_alpha_changed_rows=sum(x['alpha']!=1. for x in fallback),fallback_nontrivial_merit_rows=len(merit),fallback_changed_with_tiny_merit_rows=len(tiny),first_fallback_s=fallback[0]['time_s'] if fallback else None,last_fallback_s=fallback[-1]['time_s'] if fallback else None,maximum_native_fallback_peak=max([x['old_native_peak'] for x in fallback],default=None),maximum_minimax_fallback_peak=max([x['minimax_peak'] for x in fallback],default=None),maximum_instant_peak_reduction=max([x['peak_reduction'] for x in fallback],default=None),worst_native_peak_increase=maxworse,maximum_LP_objective_discrepancy=maxlp,synthetic_LP_cases=32,synthetic_LP_maximum_discrepancy=max(synthetic),feasible_rows_with_changed_alpha_due_shadow_history=feasiblechanged,shadow_changed_rows=len(scalesdiff),fallback_rows=fallback,top_merit_rows=sorted(merit,key=lambda x:x['peak_reduction'],reverse=True)[:10],tiny_merit_rows=tiny,qualification='SavedRstates only. Later shadowalpha depends on previous changedfallback; no newphysicalpath/stability/jerk claim. Tiny objective changes may be driven by nearlyflat numericallysmallgaincolumns and are disclosed; no policy tuning based on this audit.')
 save(out/'report.json',report)
 with (out/'signals.csv').open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 save(out/'artifact_manifest.json',dict(files={p.name:bind(p) for p in out.iterdir() if p.is_file()}));print(json.dumps({k:clean(v) for k,v in report.items() if k not in ['fallback_rows','top_merit_rows','tiny_merit_rows']}))
if __name__=='__main__':main()
