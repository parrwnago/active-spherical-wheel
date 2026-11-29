"""Later I111 explanatory PDF from closed reports; no consumer/gate/source mutation."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1]
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def main(out):
 out.mkdir(exist_ok=False);inputs=[BASE/'evaluation/completed_stage01/report.json',BASE/'evaluation/completed_stage01/signals.npz',BASE/'verification/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',BASE/'campaign/outputs_sealed.json'];save(out/'registered_before_reading.json',dict(source=bind(Path(__file__)),inputs={str(p):bind(p) for p in inputs},scope='Later explanatory reading, outcomes already known. Closed registered metrics/thresholds unchanged; no new physics or acceptance criteria.',qa='PNG pages are direct figure previews, not PDF rasterizations.'))
 r=json.loads(inputs[0].read_text());v=json.loads(inputs[2].read_text());comparison=json.loads(inputs[3].read_text());assert comparison['all_agree'];cases=r['cases'];pair=r['paired'];d=r['definitions'];arms=['N','C','P'];colors=['#1f77b4','#d17700','#b42644']
 with np.load(inputs[1],allow_pickle=False) as z:signals={k:z[k].copy() for k in z.files}
 plt.rcParams.update({'font.size':9.5,'pdf.fonttype':42});pdf=out/'I111-coordinated-preview-findings.pdf'
 def page(title):f=plt.figure(figsize=(11.69,8.27));f.text(.05,.95,title,size=16,weight='bold');return f
 def emit(writer,f,n):writer.savefig(f);f.savefig(out/f'page_{n}.png',dpi=150);plt.close(f)
 def maximum(case,win,key,scale=1):q=case['windows'][win][key];return None if q is None else q['maximum']*scale
 def fmt(x):return 'censored' if x is None else f'{x:.3f}'
 with PdfPages(pdf) as writer:
  f=page('I-111: coordinated references were valid, but increased lateral departure')
  rows=[]
  for arm in arms:
   q=cases['bank_'+arm];rows.append([arm,fmt(maximum(q,'whole','abs_signed_cross_m',1000)),fmt(q['windows']['moving']['geometric_error_m']['rms']*1000),fmt(q['windows']['moving']['timed_error_m']['rms']*1000),fmt(maximum(q,'final','goal_distance_m',1000)),fmt(maximum(q,'final','total_angular_speed_rad_s')),f'{sum(x["passed"] for x in q["performance_checks"])}/12',f'{sum(x["passed"] for x in q["raw_current_native_target_view"]["performance_checks"])}/12'])
  ax=f.add_axes([.05,.62,.90,.22]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Arm','Whole cross\npeak(mm)','Moving cross\nRMS(mm)','Moving timed\nRMS(mm)','Final2s goal\nmax(mm)','Final2s fullω\nmax(rad/s)','USED\nchecks','Raw-current\nchecks'],cellLoc='center',loc='center');table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,2.0)
  lines=['N: unchanged native LQR + momentum observer + contact feedforward +120ms local geometric preview.',
   'C: native current tilt through the same .08s/15deg/s shaper; angular rate and rolling references coordinated.',
   'P: C plus ideal-map future-minus-current tilt contrast at nominal t+.5s versus t, limited to2deg.',
   'All three recorded32.5s without physical failure; all12 absolute checks pass in BOTH attitude-target views.',
   'Primary benefit failed: P required20% lower cross peak than N AND10% lower than C, for whole and moving windows.',
   'Actual whole peaks: N28.913mm → C43.204mm → P68.303mm. The preview candidate is rejected.',
   'P has lower acceleration, absolute tilt and full-angular-speed peaks; these do not compensate for worse path tracking.',
   'C−N combines shaping and coordination. P−C isolates the added ideal-map contrast on that shared method.',
   'These are numerical study settings, not hardware limits. This is one bank, one phase, one fixed preview setting.',
   'No camera/SLAM was simulated. No future physical contact/load or force was available to the controller.']
  f.text(.06,.55,'\n'.join(lines),size=10.5,va='top',linespacing=1.7);emit(writer,f,1)
  f,axs=plt.subplots(3,1,figsize=(11.69,8.27),sharex=True)
  for arm,color in zip(arms,colors):
   prefix='bank_'+arm+'__';t=signals[prefix+'time_s']
   for ax,key,scale in zip(axs,['signed_cross_m','signed_along_clock_m','acceleration_50ms_3d_m_s2'],[1000,1000,1]):ax.plot(t,signals[prefix+key]*scale,label=arm,color=color)
  for ax,label in zip(axs,['Signed cross Y(mm)','Signed along-clock X(mm)','50ms acceleration(m/s²)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(ncol=3);ax.set_xlim(0,32.5);ax.axvspan(0,5.916666666666667,color='gray',alpha=.08);ax.axvline(22.5,color='gray',ls=':')
  axs[-1].set_xlabel('Physical time(s)');f.suptitle('Whole recording: earlier departure is included in the primary cross-peak test',size=14,weight='bold');f.text(.075,.035,'Shaded: pre-entry clock until NOMINAL reference reaches x=.25m (5.9167s), not measured contact onset.\nDotted: planned stop22.5s. Signed along-clock error and geometric cross error are distinct.',size=10);f.tight_layout(rect=(.02,.09,.99,.95));emit(writer,f,2)
  f,axs=plt.subplots(3,1,figsize=(11.69,8.27),sharex=True)
  for arm,color in zip(arms,colors):
   prefix='bank_'+arm+'__';t=signals[prefix+'time_s'];axs[0].plot(t,signals[prefix+'native_up_error_deg'],label=arm+' used target',color=color);axs[1].plot(t,signals[prefix+'raw_current_native_up_error_deg'],label=arm+' raw-current-native target',color=color);axs[2].plot(t,signals[prefix+'total_angular_speed_rad_s']*180/np.pi,label=arm,color=color)
  for ax,label in zip(axs,['Actual body→USED\ntarget error(deg)','Actual body→raw current\nnative target error(deg)','Full angular\nspeed(deg/s)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(ncol=3);ax.set_xlim(0,32.5);ax.axvline(22.5,color='gray',ls=':');ax.axvspan(30.5,32.5,color='gray',alpha=.10)
  axs[-1].set_xlabel('Physical time(s)');f.suptitle('A changed target is evaluated separately from the current native target',size=14,weight='bold');f.text(.075,.035,'Raw-current-native means the native target at EACH candidate’s current state/history, not a separate native rollout.\nShaded final30.5–32.5s is the fixed settling window; full angular norm is required, not world-Z yaw alone.',size=10);f.tight_layout(rect=(.02,.09,.99,.95));emit(writer,f,3)
  f=page('Why this study is a rejection, despite successful completion and smoother motion')
  guardrows=[]
  for arm in ['C','P']:
   for item in pair['engineering_guards'][arm]['checks']:
    if item['name'].startswith('absolute_'):continue
    if not item['passed']:guardrows.append([arm,item['name'],fmt(item.get('candidate')),fmt(item.get('limit'))])
  ax=f.add_axes([.06,.56,.88,.28]);ax.axis('off');table=ax.table(cellText=guardrows,colLabels=['Arm','Additional guard FAILED','Actual','Limit'],cellLoc='left',loc='center',colWidths=[.07,.58,.17,.18]);table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,1.6)
  prefix=v['C_P_preview_only_prefix'];lines=[f'Native parity: all50 N precision arrays byte-exact to I109. C/P prefix is exact until contrast activates at{prefix["first_nonzero_map_contrast_s"]:.3f}s.',
   f'Independent metric comparison: {comparison["comparisons"]} selected values agree, max discrepancy{comparison["maximum_numeric_discrepancy"]:.3g}.',
   'Independent body/world frame, minimal-up derivative, point Jacobians, Ω×r rolling RHS and LS checks all pass.',
   'Solver success and numerical policy validity pass; bounded activity/residual rows remain separately reported.',
   'Coordination is a kinematic consistency condition. It does not certify the dynamics can follow the reference.',
   'This experiment establishes a regression for this fixed method; it does not identify a unique physical cause.',
   'The native baseline remains selected. No default, observer, gain bank, actuator cap or sensor setup is changed.',
   'Process evidence: exactly3 fresh episodes, fixed windows/criteria before outcomes; rejected method preserved.',
   'Static setup mistakes (ambiguous model path and cross-XML ID assumption) were caught before physics and retained.',
   'Direct source PNG pages were visually reviewed; structural PDF checks are separate from PDF rasterization.']
  f.text(.06,.48,'\n'.join(lines),size=10.3,va='top',linespacing=1.65);emit(writer,f,4)
 save(out/'reading.json',dict(primary_promising=pair['P_promising_for_further_study'],adopted=False,scope='Later explanation only; all criteria remain predeclared. No new physical experiments.',prebank_exposure_qualification='Frozen held-start exposure can include last hold through5.920s, up to3.333ms beyond nominal5.916667 boundary; not disturbance latency. Primary crosspeak criteria unaffected.',qa='PNGpages are direct source-figure previews, not rasterizations of PDF.'))
 save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(pdf)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a.output)
