"""I111 matched-bank application scoring, retaining original I109 absolute metrics."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
OLD=ROOT/'results/simple_terrain_handoff_20261129/evaluation/evaluate.py'
def module(p,name):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);sys.modules[name]=m;s.loader.exec_module(m);return m
old=module(OLD,'i111_unchanged_i109_metrics');core=old.core
bind,clean,write,arrays=old.binding,old.clean,old.write,old.arrays
DEFS=HERE/'definitions.json';REG=HERE/'registered_stage01/registration.json'
def sources():
 deps=[Path(__file__),DEFS,BASE/'protocol/design_scope.json',OLD,old.I108,old.I91,core.LEGACY_PATH,ROOT/'src/spherical_wheel/offroad_experiments.py',ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json']
 return list(dict.fromkeys(deps))
def register():
 d=json.loads(DEFS.read_text());assert d['status']=='FINAL';REG.parent.mkdir(exist_ok=False)
 write(REG,dict(iteration='I-111',definitions=d,sources={str(p.relative_to(ROOT)):bind(p) for p in sources()},scope='Original I109 twelve absolute application metrics plus prospective paired cross-peak hypothesis/continuation guards. New bank cases only; numeric arrays not opened.'))
 for p in sources():q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def paired(reports,d):
 n,c,p=[reports['bank_'+arm] for arm in ['N','C','P']];tol=d['continuation_guard']['numeric_tolerance'];benefit=[];diagnostic=[]
 for window in d['paired_hypothesis']['windows']:
  for ref,label,reduction in [(n,'N',d['paired_hypothesis']['P_vs_N_cross_peak_reduction']),(c,'C',d['paired_hypothesis']['P_vs_C_cross_peak_reduction'])]:
   a=ref['windows'][window]['abs_signed_cross_m'];b=p['windows'][window]['abs_signed_cross_m'];ok=bool(p['complete_no_physical_failure'] and ref['complete_no_physical_failure'] and a and b and b['maximum']<=(1-reduction)*a['maximum']+tol)
   benefit.append(dict(name='P_vs_'+label+'_'+window+'_cross_peak',reference=None if not a else a['maximum'],candidate=None if not b else b['maximum'],relative_reduction=None if not a or not b or a['maximum']==0 else 1-b['maximum']/a['maximum'],required_reduction=reduction,passed=ok))
  a=n['windows'][window]['abs_signed_cross_m'];b=c['windows'][window]['abs_signed_cross_m'];diagnostic.append(dict(name='C_vs_N_'+window+'_cross_peak',native=None if not a else a['maximum'],current=None if not b else b['maximum'],relative_reduction=None if not a or not b or a['maximum']==0 else 1-b['maximum']/a['maximum']))
 cfg=d['continuation_guard'];guards={}
 for arm,row in [('C',c),('P',p)]:
  tests=[dict(name='absolute_used_'+q['name'],passed=q['passed']) for q in row['performance_checks']]+[dict(name='absolute_raw_current_native_'+q['name'],passed=q['passed']) for q in row['raw_current_native_target_view']['performance_checks']]+[dict(name='declared_feature_numerical_success',passed=row['feature_numerics']['all_solver_success']),dict(name='independent_reference_policy_integrity',passed=row['independent_reference_policy_integrity_valid'])]
  groups=[('whole',cfg['whole_peak_keys'],'maximum',cfg['whole_peak_multiplier'],{}),('moving',cfg['moving_RMS_keys'],'rms',cfg['moving_RMS_multiplier'],{}),('final',list(cfg['final_additive_margins']),'maximum',1.,cfg['final_additive_margins'])]
  for window,keys,stat,mult,margins in groups:
   for key in keys:
    a=n['windows'][window][key];b=row['windows'][window][key];limit=None if not a else mult*a[stat]+margins.get(key,0.);tests.append(dict(name=window+'_'+key+'_'+stat,native=None if not a else a[stat],candidate=None if not b else b[stat],limit=limit,passed=bool(n['window_coverage'][window]['complete'] and row['window_coverage'][window]['complete'] and a and b and b[stat]<=limit+tol)))
  guards[arm]=dict(checks=tests,passed=all(q['passed'] for q in tests))
 activated=p['feature_numerics']['preview_activated'];guards['P']['checks'].append(dict(name='preview_information_activated',passed=activated));guards['P']['passed']=guards['P']['passed'] and activated
 return dict(P_cross_peak_hypothesis=benefit,P_hypothesis_passed=all(q['passed'] for q in benefit) and activated,C_vs_N_diagnostic=diagnostic,engineering_guards=guards,P_promising_for_further_study=all(q['passed'] for q in benefit) and guards['P']['passed'],adopted=False)
def run(a):
 reg=json.loads(REG.read_text());d=reg['definitions']
 for p,b in reg['sources'].items():assert bind(ROOT/p)==b,p
 out=a.output.resolve();out.mkdir(exist_ok=False);paths={}
 for variant in d['variants']:
  job='bank_'+variant;outer=a.campaign.resolve()/job;paths[job]={k:outer/f for k,f in dict(precision='precision.npz',summary='summary.json',features='feature_rows.jsonl',substeps='substeps.npz',outcome='outcome.json').items()}
 write(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={**{str(p.relative_to(ROOT)):bind(p) for group in paths.values() for p in group.values()},str(a.verification_report.resolve().relative_to(ROOT)):bind(a.verification_report)}));independent=json.loads(a.verification_report.read_text());raw={job:arrays(ps['precision']) for job,ps in paths.items()};n=raw['bank_N'];reports={};series={};initial={}
 for job,p in raw.items():
  initial[job]={k:old.exact(p[k][:1],n[k][:1]) for k in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']};assert all(initial[job].values()),job
  t=p['time_s'];assert len(t)>1 and abs(t[0])<1e-8 and t[-1]<=d['end_s']+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8);assert np.array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1)
  features=[json.loads(x) for x in paths[job]['features'].read_text().splitlines()];assert len(features)==len(t)
  s=old.signals(p,n,d);summary=json.loads(paths[job]['summary'].read_text());report=old.summarize(p,s,summary,d)
  rawview=dict(p,exact_reference_quat=np.asarray([row['raw_native_reference_quat'] for row in features],float));rawsignals=old.signals(rawview,n,d);rawreport=old.summarize(rawview,rawsignals,summary,d);s['raw_current_native_up_error_deg']=rawsignals['native_up_error_deg'];report.update(raw_current_native_target_view=dict(performance_checks=rawreport['performance_checks'],performance_passed=rawreport['performance_passed'],windows={name:row['native_up_error_deg'] for name,row in rawreport['windows'].items()},qualification='Parallel original12view substituting only the same-state raw-current-native attitude target; no threshold changed. Official own-target criteria remain separate.'),commands=core.command_metrics(p),contact_assignment=old.contacts(p),spatial=old.spatial(p,d),outer_outcome=json.loads(paths[job]['outcome'].read_text()),own_reference_angle_qualification=d['reference_qualification'])
  dt=np.r_[np.diff(t),0.];held=p['command_held_after_row'];cross_descriptive={}
  for window,(lo,hi) in d['windows_s'].items():
   mask=core.mask(t,lo,hi);hm=held&(t>=lo-1e-8)&(t<hi-1e-8);cross_descriptive[window]=dict(absolute_cross_area_m_s=float(np.trapz(abs(s['signed_cross_m'][mask]),t[mask])) if mask.sum()>1 else None,absolute_cross_RMS_m=old.stat(t,s['abs_signed_cross_m'],mask),held_above_threshold_s={str(level):float(dt[hm&(abs(s['signed_cross_m'])>level)].sum()) for level in [.002,.005,.010]})
  report['cross_descriptive']=cross_descriptive
  if job=='bank_N':numerics=dict(all_solver_success=True,bounded_fallback_rows=0,bound_active_rows=0,nonzero_velocity_residual_rows=0,qualification='Native numerical policy is preserved; no new coordination allocator.')
  else:
   aa=[row['feature']['allocation'] for row in features];numerics=dict(all_solver_success=all(q['solver_success'] for q in aa) and all(row['feature']['coordination_numerical_valid'] for row in features),failed_solver_rows=sum(not q['solver_success'] for q in aa),preview_activated=any(np.any(np.asarray(row['feature']['reference_generator']['map_contrast_rad'])!=0) for row in features),bounded_fallback_rows=sum(q['bounded_fallback'] for q in aa),bound_active_rows=sum(bool(np.any(q['active_bounds'])) for q in aa),nonzero_velocity_residual_rows=sum(bool(np.linalg.norm(q['residual_xy'])>1e-8) for q in aa),qualification='Declared feature arithmetic only; exact rolling is not claimed for nonzero residual or active limits. Terminal row included in numerical integrity, separately unheld for command exposure.')
  report['feature_numerics']=numerics;report['independent_reference_policy_integrity_valid']=independent['cases'][job]['reference_policy_integrity']['passed'] and (job!='bank_P' or independent['C_P_preview_only_prefix']['passed'])
  sub=arrays(paths[job]['substeps']);ids=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][ids]);assert np.all(p['native_observer_update_count']==1) and np.all(p['mirror_previous_applied_matches_physical'])
  force,fseries=old.force_summary(sub,d);report['contact_forces']=force;report['substep_actual_input_chain_verified']=True;reports[job]=report;series[job]={**s,**fseries}
 pair=paired(reports,d)
 write(out/'report.json',dict(iteration='I-111',definitions=d,cases=reports,initial_physical_observer_prior_equal=initial,paired=pair,no_automatic_adoption=True,scope='Absolute performance and prospective paired comparisons. Controller/reference-policy integrity independently audited; this scorer alone does not certify feature correctness.'))
 np.savez_compressed(out/'signals.npz',**{job+'__'+key:v for job,s in series.items() for key,v in s.items() if isinstance(v,np.ndarray)})
 fig,axes=plt.subplots(6,1,figsize=(12,14),sharex=True)
 for job,s in series.items():
  for ax,key,scale in zip(axes[:5],['signed_cross_m','signed_along_clock_m','native_up_error_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2'],[1000,1000,1,180/np.pi,1]):ax.plot(s['time_s'],s[key]*scale,label=job)
  axes[5].step(s['time_s'],raw[job]['exact_applied'][:,3],where='post',label=job+' belt A')
 for ax,label in zip(axes,['Cross Y(mm)','Along-clock X(mm)','Body→USED target(deg)','Full angular speed(deg/s)','50ms acceleration(m/s²)','Applied belt A(m/s)']):ax.set_ylabel(label);ax.set_xlim(0,d['end_s']);ax.grid(alpha=.2);ax.legend();ax.axvspan(0,5,color='gray',alpha=.08);ax.axvline(22.5,ls=':',color='gray')
 axes[-1].set_xlabel('Physical time(s)');fig.suptitle('I111: full recorded clock, no earlier departure hidden');fig.tight_layout();fig.savefig(out/'comparison.png',dpi=140);fig.savefig(out/'comparison.pdf');plt.close(fig)
 write(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps(clean(dict(cases={k:dict(complete=v['complete_no_physical_failure'],application_pass=v['performance_passed']) for k,v in reports.items()},paired=pair))))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--verification-report',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
