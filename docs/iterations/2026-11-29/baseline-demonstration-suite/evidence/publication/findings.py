"""I113 fixed nine-case findings/plots, from official closed reports only."""
from pathlib import Path
import argparse,hashlib,json,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'findings_registered_stage01/registration.json'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def register():
 REG.parent.mkdir(exist_ok=False);paths=[Path(__file__),HERE/'plan.json',BASE/'evaluation/definitions.json',BASE/'fixture/settings.json',BASE/'protocol/design_scope_stage01.json'];save(REG,dict(sources={str(p.relative_to(ROOT)):bind(p) for p in paths},new_case_arrays_opened=False,scope='FixedallninecasePDF/report; no outcome-based selection, newmetrics/gates orcontroller change.'))
 for p in paths:q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def run(a):
 reg=json.loads(REG.read_text())
 for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
 report=a.report.resolve();comparison=a.comparison.resolve();signals=report.with_name('signals.npz');out=a.output.resolve();out.mkdir(exist_ok=False);save(out/'registered_before_reports.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for p in [report,comparison,signals]},scope='Closedofficialmetrics only. DirectsourcePNGpreviews are notPDF rasterizations.'));r=json.loads(report.read_text());v=json.loads(comparison.read_text());assert v['all_agree'] and r['full_nine_case_suite'] and r['case_count']==9;d=r['definitions'];cases=r['cases'];order=d['case_ids'];assert set(cases)==set(order)
 with np.load(signals,allow_pickle=False) as z:s={k:z[k].copy() for k in z.files}
 plt.rcParams.update({'font.size':9,'pdf.fonttype':42});pdf=out/'I113-baseline-trajectory-demonstrations.pdf'
 def fmt(x):return 'censored' if x is None else f'{x:.3g}'
 def maximum(q,window,key,scale=1):x=q['windows'][window][key];return None if x is None else x['maximum']*scale
 def page(title):f=plt.figure(figsize=(11.69,8.27));f.text(.04,.95,title,size=16,weight='bold');return f
 def emit(writer,f,i):writer.savefig(f);f.savefig(out/f'page_{i}.png',dpi=160);plt.close(f)
 with PdfPages(pdf) as writer:
  f=page('I-113: the same native baseline on three routes and three terrain settings');rows=[]
  for key in order:
   q=cases[key];tail=q['window_coverage']['final']['complete'];rows.append([key.removesuffix('_N'),fmt(q['end_s']),fmt(maximum(q,'whole','timed_error_m',1000)),fmt(q['windows']['moving']['geometric_error_m']['rms']*1000 if q['windows']['moving']['geometric_error_m'] else None),fmt(maximum(q,'whole','abs_signed_cross_m',1000)),fmt(maximum(q,'final','goal_distance_m',1000) if tail else None),fmt(maximum(q,'final','total_angular_speed_rad_s',180/np.pi) if tail else None),f'{sum(x["passed"] for x in q["performance_checks"])}/12','yes' if q['complete_no_physical_failure'] else 'NO'])
  ax=f.add_axes([.03,.43,.94,.43]);ax.axis('off');tab=ax.table(cellText=rows,colLabels=['Case','End(s)','Timed peak\n(mm)','Moving spatial\nRMS(mm)','Phase cross\npeak(mm)','Final2s goal\nmax(mm)','Final2s fullω\nmax(deg/s)','Checks','Complete'],cellLoc='center',loc='center',colWidths=[.16,.07,.11,.14,.12,.12,.13,.07,.08]);tab.auto_set_font_size(False);tab.set_fontsize(8.3);tab.scale(1,1.8)
  text=['Native LQR + momentum observer + inferred-contact feedforward +120ms geometric preparation; original gains, no heading helper.',
   'One shaft phase −1rad. Flat/bank yaw0; Mars site[−2.4,10], rotation/yaw113°. These are demonstrations, not a terrain-only causal ablation.',
   'Same LOCAL shapes/time: straight32.5s total, S56s, eight139s; each includes the full10s planned goal hold.',
   'All12 absolute criteria are unchanged from I109. Arrival alone is insufficient: balance, speed and full-platform rotation must settle.',
   'No source/controller/default tuning from outcomes. Early endings remain failures with censored final windows and unavailable video panels.',
   'Official errors use raw pose and analytic reference. Legacy summary cross/along is fixed initial-axis projection, not curved-route error.',
   'Mars eight is retained rough-stress outside the historical moderate slope screen; bank6° denotes cross-grade, not global corridor slope.']
  f.text(.045,.35,'\n'.join(text),va='top',size=9.7,linespacing=1.65);emit(writer,f,1)
  f,axs=plt.subplots(1,3,figsize=(11.69,8.27));colors=['#2673ac','#cc7b00','#ad2c41']
  for ax,route in zip(axs,d['routes']):
   p=s['flat_'+route+'_N__path_local_xy'];ax.plot(p[:,0],p[:,1],'--',color='#444444',label='Nominal path')
   for terrain,color in zip(d['maps'],colors):
    q=s[terrain+'_'+route+'_N__local_xy'];ax.plot(q[:,0],q[:,1],label=terrain,color=color)
   ax.set(title=route,xlabel='Local X(m)',ylabel='Local Y(m)',aspect='equal');ax.grid(alpha=.2);ax.legend(fontsize=8)
  f.suptitle('Local geometry: all recorded traces, complete nominal paths',size=15,weight='bold');f.text(.045,.07,'A figure-eight crossing can make nearest spatial distance small on another branch. Same-clock target, velocity and phase remain separate.\nMars is shown in its declared local frame for readability; the recorded world placement and initial yaw differ from flat/bank.\nTraces stop where recordings stop. The complete nominal curve does not imply a case completed it.',size=10);f.tight_layout(rect=(.02,.18,.99,.94));emit(writer,f,2)
  f=page('Same twelve absolute application checks: all nine outcomes retained');rows=[];first=cases[order[0]]['performance_checks']
  for i,item in enumerate(first):
   assert all(cases[key]['performance_checks'][i]['name']==item['name'] for key in order);rows.append([item['name'],*['PASS' if cases[key]['performance_checks'][i]['passed'] else 'FAIL' for key in order]])
  ax=f.add_axes([.025,.32,.95,.54]);ax.axis('off');tab=ax.table(cellText=rows,colLabels=['Check',*[key.removesuffix('_N').replace('_','\n') for key in order]],cellLoc='center',loc='center',colWidths=[.37,*([.07]*9)]);tab.auto_set_font_size(False);tab.set_fontsize(7.3);tab.scale(1,1.9)
  f.text(.04,.22,'Final2s require goal≤20mm, XYspeed≤.02m/s, body-to-target≤2°, absolute tilt≤15° and total angular speed≤.05rad/s.\nFull angular norm is used, not yaw alone. The commanded heading remains free. Missing final coverage cannot pass.\nStatic terrain screening and completion are separate from these application checks; no numerical improvement claim is made across settings.',size=10,va='top',linespacing=1.8);emit(writer,f,3)
  f,axs=plt.subplots(3,2,figsize=(11.69,8.27))
  for row,route in enumerate(d['routes']):
   stop=d['start_s']+d['moving_duration_s'][route]
   for terrain,color in zip(d['maps'],colors):
    key=terrain+'_'+route+'_N__';t=s[key+'time_s'];axs[row,0].plot(t,s[key+'timed_error_m']*1000,label=terrain,color=color);mask=t>=stop-1e-8;axs[row,1].plot(t[mask]-stop,s[key+'total_angular_speed_rad_s'][mask]*180/np.pi,label=terrain,color=color)
   axs[row,0].set(title=route+' / timed error',xlabel='Physical time(s)',ylabel='Timed XY error(mm)',xlim=(0,d['end_s'][route]));axs[row,0].axvline(stop,color='gray',ls=':');axs[row,1].set(title=route+' / complete planned goal window',xlabel='Time after planned stop(s)',ylabel='Full angular speed(deg/s)',xlim=(0,10));axs[row,1].axhline(.05*180/np.pi,color='black',ls=':',label='Final2s rotation limit');axs[row,1].axvspan(8,10,color='gray',alpha=.1)
  for ax in axs.flat:ax.grid(alpha=.2);ax.legend(fontsize=7)
  f.suptitle('Tracking and settling: all observed motion and fixed planned stop clocks',size=14,weight='bold');f.text(.045,.025,'No continuation is invented after a case ends. Goal plots are empty where a recording did not reach the planned hold.\nThe last10s clips run at normal speed; full route videos run at2x. All are recorded Gazebo poses rendered without dynamics.',size=9.5);f.tight_layout(rect=(.01,.08,.99,.94));emit(writer,f,4)
 save(out/'reading.json',dict(cases=order,case_count=9,all_cases_pass=r['all_selected_cases_pass'],scope='Baseline demonstrations only; no changedcontroller or causal terrain-improvement claim. SourcePNGpages are directfigure previews, not rasterizedPDF inspection.'));save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(pdf)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--report',type=Path);p.add_argument('--comparison',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
