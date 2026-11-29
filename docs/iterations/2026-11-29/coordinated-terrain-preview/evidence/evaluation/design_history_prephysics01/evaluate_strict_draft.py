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
 deps=[Path(__file__),DEFS,OLD,old.I108,old.I91,core.LEGACY_PATH,ROOT/'src/spherical_wheel/offroad_experiments.py',ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json']
 return list(dict.fromkeys(deps))
def register():
 d=json.loads(DEFS.read_text());assert d['status']=='FINAL';REG.parent.mkdir(exist_ok=False)
 write(REG,dict(iteration='I-111',definitions=d,sources={str(p.relative_to(ROOT)):bind(p) for p in sources()},scope='Original I109 twelve absolute application metrics plus prospective paired cross-peak hypothesis/continuation guards. New bank cases only; numeric arrays not opened.'))
 for p in sources():q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def paired(n,c,d):
 checks=[];factor=1-d['paired_hypothesis']['relative_cross_peak_reduction'];tol=d['continuation_guard']['numeric_tolerance']
 for window in d['paired_hypothesis']['windows']:
  a=n['windows'][window]['abs_signed_cross_m'];b=c['windows'][window]['abs_signed_cross_m'];ok=bool(c['complete_no_physical_failure'] and n['complete_no_physical_failure'] and a and b and b['maximum']<=factor*a['maximum']+tol)
  checks.append(dict(name=window+'_cross_peak_meaningfully_reduced',native=None if not a else a['maximum'],candidate=None if not b else b['maximum'],relative_reduction=None if not a or not b or a['maximum']==0 else 1-b['maximum']/a['maximum'],required_reduction=1-factor,passed=ok))
 guards=[]
 baseline={x['name']:x for x in n['performance_checks']}
 for q in c['performance_checks']:guards.append(dict(name='no_new_failure_'+q['name'],passed=not baseline[q['name']]['passed'] or q['passed']))
 for window,keys in [('whole',d['continuation_guard']['no_worse_whole_peaks']),('final',d['continuation_guard']['no_worse_final_maxima'])]:
  for key in keys:
   a=n['windows'][window][key];b=c['windows'][window][key];guards.append(dict(name='no_worse_'+window+'_'+key,native=None if not a else a['maximum'],candidate=None if not b else b['maximum'],passed=bool(n['window_coverage'][window]['complete'] and c['window_coverage'][window]['complete'] and a and b and b['maximum']<=a['maximum']+tol)))
 return dict(cross_peak_hypothesis=checks,hypothesis_passed=all(q['passed'] for q in checks),continuation_guards=guards,continuation_guard_passed=all(q['passed'] for q in guards),continue_research_candidate=all(q['passed'] for q in checks+guards),adopted=False)
def run(a):
 reg=json.loads(REG.read_text());d=reg['definitions']
 for p,b in reg['sources'].items():assert bind(ROOT/p)==b,p
 out=a.output.resolve();out.mkdir(exist_ok=False);paths={}
 for variant in d['variants']:
  job='bank_'+variant;outer=a.campaign.resolve()/job;paths[job]={k:outer/f for k,f in dict(precision='precision.npz',summary='summary.json',features='feature_rows.jsonl',substeps='substeps.npz',outcome='outcome.json').items()}
 write(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for group in paths.values() for p in group.values()}));raw={job:arrays(ps['precision']) for job,ps in paths.items()};n=raw['bank_N'];reports={};series={};initial={}
 for job,p in raw.items():
  initial[job]={k:old.exact(p[k][:1],n[k][:1]) for k in ['exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench','exact_observer_generalized','exact_nominal_joints_before']};assert all(initial[job].values()),job
  t=p['time_s'];assert len(t)>1 and abs(t[0])<1e-8 and t[-1]<=d['end_s']+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8);assert np.array_equal(p['command_held_after_row'],np.arange(len(t))<len(t)-1)
  s=old.signals(p,n,d);summary=json.loads(paths[job]['summary'].read_text());report=old.summarize(p,s,summary,d);report.update(commands=core.command_metrics(p),contact_assignment=old.contacts(p),spatial=old.spatial(p,d),outer_outcome=json.loads(paths[job]['outcome'].read_text()),own_reference_angle_qualification=d['reference_qualification'])
  sub=arrays(paths[job]['substeps']);ids=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and np.array_equal(sub['held_input'],p['exact_applied'][ids]);assert np.all(p['native_observer_update_count']==1) and np.all(p['mirror_previous_applied_matches_physical'])
  force,fseries=old.force_summary(sub,d);report['contact_forces']=force;report['substep_actual_input_chain_verified']=True;reports[job]=report;series[job]={**s,**fseries}
 pair={job:paired(reports['bank_N'],row,d) for job,row in reports.items() if job!='bank_N'}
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
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
