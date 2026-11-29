"""Later I109 reading PDF from closed reports; no new controller/metric/gate."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
BASE=Path(__file__).resolve().parents[1]
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2);f.write('\n')
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--report',type=Path,required=True);ap.add_argument('--comparison',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=False);profile=BASE/'analysis/profiles_stage01/terrain_profiles.png';signals=a.report.with_name('signals.npz');cause=BASE/'analysis/cause_scope_stage01/report.json';inputs=[a.report,a.comparison,profile,signals,cause];write(a.output/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p):bind(p) for p in inputs},scope='Laterreadingfiguresonly, closedmetrics/thresholdsunchanged. PNGpagesaredirectsourcefigurepreviews, notoriginalPDFrasterization.'));r=json.loads(a.report.read_text());comparison=json.loads(a.comparison.read_text());assert comparison['all_agree'];d=r['definitions'];cases=r['cases'];scope=json.loads(cause.read_text());assert all(x['moving_peaks']['N']['timed_error_m']['time_s']<x['first_differences']['exact_applied']['first_numeric']['time_s'] for x in scope['maps'].values());assert all(cases[t+'_N']['policy_ledger']['enabled_clock_held_B_step_max_m_s']<.015 for t in d['maps']);jobs=[f'{t}_{v}' for t in d['maps'] for v in d['variants']];pdf=a.output/'I109-simple-terrain-findings.pdf'
 def page(title):
  f=plt.figure(figsize=(11.69,8.27));f.text(.04,.95,title,size=17,weight='bold');return f
 def save(out,fig,n):out.savefig(fig);fig.savefig(a.output/f'page_{n}.png',dpi=140);plt.close(fig)
 def maximum(row,window,key,scale=1):
  q=row['windows'][window][key];return None if q is None else q['maximum']*scale
 def fmt(x):return 'censored' if x is None else f'{x:.4g}'
 with PdfPages(pdf) as out:
  f=page('I-109: three controlled maps, same robot and controller family');ax=f.add_axes([.02,.08,.96,.84]);ax.imshow(plt.imread(profile));ax.axis('off');f.text(.04,.025,'No Mars rocks or terrain holes. Existing robot hemisphere seam remains. Physical mesh and analytic mirror differ slightly; static audit retained.',size=10);save(out,f,1)
  f=page('All six recordings: completion and application checks remain separate');rows=[]
  for name in jobs:
   row=cases[name];complete=row['complete_no_physical_failure'];tail=row['window_coverage']['final']['complete'];rows.append([name,f"{row['end_s']:.3f}",'yes' if complete else 'NO',fmt(maximum(row,'whole','abs_signed_cross_m',1000)),fmt(maximum(row,'whole','timed_error_m',1000)),fmt(maximum(row,'final','goal_distance_m',1000) if tail else None),fmt(maximum(row,'final','total_angular_speed_rad_s',180/np.pi) if tail else None),f"{sum(x['passed'] for x in row['performance_checks'])}/12"])
  ax=f.add_axes([.04,.44,.92,.39]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Case','End\n(s)','Full\nrecording','Cross peak\n(mm)','Timed peak\n(mm)','Final2s goal\nmax(mm)','Final2s fullω\nmax(deg/s)','Checks\npassed'],cellLoc='left',loc='center',colWidths=[.15,.08,.10,.13,.13,.15,.16,.10]);table.auto_set_font_size(False);table.set_fontsize(10);table.scale(1,2.0)
  text=['One phase (-1rad), initial yaw0, straight+x1.2m; planned stop22.5s, end32.5s.',
   'Native belt-B steps are already below.015m/s on all3maps; the slew limit is not exercised.',
   'N uses native output. S0 shapes ONLY final belt B from time0; belt A remains native.',
   'Shared moving timed-error peaks precede the first modified B input and physical divergence.',
   'Final2s values refer to fixed30.5–32.5s, not the last2s of an early-ended recording.',
   'Missing final coverage is censored and cannot pass settling; final sample is not final-window maximum.',
   f"Independent comparison: {comparison['comparisons']} fields agree; max discrepancy {comparison['maximum_numeric_discrepancy']:.3g}.",
   'Ramp S0 final full-angular max.050770rad/s exceeds.05; all3 native cases pass.',
   'These six recordings do not establish a global controller fix, stability proof or hardware performance.']
  f.text(.04,.36,'\n'.join(text),size=11,va='top',linespacing=1.55);save(out,f,2)
  f=page('Unchanged absolute application thresholds; actual terrain reach');rows=[]
  for i,check in enumerate(cases[jobs[0]]['performance_checks']):rows.append([check['name'],*['PASS' if cases[job]['performance_checks'][i]['passed'] else 'FAIL' for job in jobs]])
  ax=f.add_axes([.04,.45,.92,.40]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Same12 checks',*jobs],cellLoc='left',loc='center',colWidths=[.46,*([.09]*6)]);table.auto_set_font_size(False);table.set_fontsize(8.8);table.scale(1,1.55)
  reach=[]
  for job in jobs:
   c=cases[job]['spatial']['wheelcentre_crossings'];reach.append([job,fmt(c[0]['first_forward_crossing_sample_s']),fmt(c[-1]['first_forward_crossing_sample_s']),fmt(cases[job]['spatial']['outside_path_corridor_15cm_held_s'])])
  ax=f.add_axes([.10,.12,.8,.23]);ax.axis('off');table=ax.table(cellText=reach,colLabels=['Case','Centre reaches a=.25m(s)','Centre reaches d=.95m(s)','Outside ±.15m corridor(s)'],cellLoc='left',loc='center');table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,1.35);f.text(.04,.035,'Centre crossing is a spatial marker, not measured contact onset or disturbance latency. Actual loaded patch may be A, B or a rim; see station records.',size=9.5);save(out,f,3)
  with np.load(signals,allow_pickle=False) as z:
   f,axs=plt.subplots(2,3,figsize=(11.69,8.27),sharex=True)
   for col,terrain in enumerate(d['maps']):
    for variant in d['variants']:
     job=f'{terrain}_{variant}';t=z[job+'__time_s'];axs[0,col].plot(t,z[job+'__signed_cross_m']*1000,label=variant);axs[1,col].plot(t,z[job+'__signed_along_clock_m']*1000,label=variant)
    axs[0,col].set_title(terrain.capitalize());axs[1,col].set_xlabel('Physical time(s)')
    for ax in axs[:,col]:ax.grid(alpha=.2);ax.legend();ax.set_xlim(0,32.5);ax.axvline(22.5,color='gray',ls=':')
   axs[0,0].set_ylabel('Signed cross Y(mm)');axs[1,0].set_ylabel('Signed along-clock X error(mm)');f.suptitle('Recorded signed departures: fixed planned clock, no rescaling or outcome cuts',size=15,weight='bold');f.text(.05,.04,'Curves stop where a recording ends. Dotted line: planned motion stops22.5s. Terrain station times/loads are separate in the numeric report.',size=10);f.tight_layout(rect=(.02,.09,.99,.94));save(out,f,4)
 write(a.output/'artifact_manifest.json',{p.name:bind(p) for p in a.output.iterdir() if p.is_file()});print(str(pdf))
if __name__=='__main__':main()
