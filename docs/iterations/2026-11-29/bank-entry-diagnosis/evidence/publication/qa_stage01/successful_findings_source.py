"""I110 later reading figures from closed, independently compared saved-data audits."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];BASE=ROOT/'results/bank_entry_diagnosis_20261129';HERE=Path(__file__).resolve().parent
CASES=['flat_N','ramp_N','bank_N'];COLORS=['#1f77b4','#ff7f0e','#2ca02c','#d62728']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
 with Path(p).open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def files():
 paths=[Path(__file__),BASE/'protocol/scope.json',BASE/'verification/comparison_stage01/report.json',BASE/'verification/comparison_stage01/artifact_manifest.json',BASE/'verification/completed_stage01/report.json',BASE/'verification/completed_stage01/series.npz',BASE/'physics_audit/completed_stage01/report.json',BASE/'control_audit/completed_stage01/report.json',BASE/'control_audit/completed_stage01/series.npz']
 for case in CASES:paths.append(BASE/'physics_audit/completed_stage01'/case/'hold_signals.npz')
 paths.append(ROOT/'results/simple_terrain_handoff_20261129/publication/bank_full_stage02/bank_native_vs_S0_full_2x.mp4')
 return paths
def load(p):
 with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def split(z,case):return {k.split('__',1)[1]:v for k,v in z.items() if k.startswith(case+'__')}
def angle_y(n):return np.degrees(np.arctan2(n[:,1],n[:,2]))
def maxabs(x):return float(np.nanmax(abs(np.asarray(x))))
def setup():
 plt.rcParams.update({'font.size':9,'axes.titlesize':11,'axes.labelsize':9,'legend.fontsize':8,'pdf.fonttype':42})
def decorate(ax,xlim=(5,13)):
 ax.set_xlim(*xlim);ax.grid(alpha=.22);ax.axvline(7.,color='#a05d00',ls='--',lw=1);ax.axvline(8.72,color='#777777',ls=':',lw=1)
def figure(title):
 f=plt.figure(figsize=(11.69,8.27));f.text(.05,.95,title,size=16,weight='bold');return f
def main(output):
 output.mkdir(exist_ok=False)
 receipt=dict(scope='Later explanatory reading from closed registered audits; no new physics, command changes, acceptance gates or causal percentages.',files={str(p.relative_to(ROOT)):bind(p) for p in files()},fixed_figures=['Three-map whole32.5s cross comparison','Bank5–13s four-panel aligned normal/body/motion diagnostic','Bank5–13s whole-COM/root and force closure','Bank5–13s command/load ledger'],qa='PNG pages are direct source-figure previews. They are not PDF rasterizations; PDF structure/pages checked separately.')
 save(output/'registered_before_reports.json',receipt)
 comp=json.loads((BASE/'verification/comparison_stage01/report.json').read_text());assert comp['all_checks_pass']
 ir=json.loads((BASE/'verification/completed_stage01/report.json').read_text());pr=json.loads((BASE/'physics_audit/completed_stage01/report.json').read_text());cr=json.loads((BASE/'control_audit/completed_stage01/report.json').read_text());iz=load(BASE/'verification/completed_stage01/series.npz');cz=load(BASE/'control_audit/completed_stage01/series.npz')
 b=split(iz,'bank_N');c=split(cz,'bank_N');h=load(BASE/'physics_audit/completed_stage01/bank_N/hold_signals.npz');t=c['time_s'];th=h['time_s'];focus=(t>=5)&(t<=13);hf=(th>5)&(th<=13);anchor=int(np.argmin(abs(t-5)))
 setup();pdf=output/'I110-bank-entry-diagnosis.pdf';page_manifest={}
 def emit(out,f,n,also=None):
  out.savefig(f);png=output/f'page_{n}.png';f.savefig(png,dpi=150);page_manifest[str(n)]=dict(source_preview_png=png.name)
  if also:
   f.savefig(output/(also+'.png'),dpi=180);f.savefig(output/(also+'.pdf'))
  plt.close(f)
 with PdfPages(pdf) as out:
  f=figure('I-110: why does the native robot depart sideways on the bank?');ax=f.add_axes([.08,.49,.86,.34])
  table=[]
  for case,color in zip(CASES,COLORS):
   q=split(cz,case);ax.plot(q['time_s'],q['y']*1000,label=case.removesuffix('_N').capitalize(),color=color)
   ff=(q['time_s']>=5)&(q['time_s']<=13);v=ir['cases'][case]['windows']['focus'];table.append([case,f'{maxabs(q["y"])*1000:.2f}',f'{maxabs(q["vy"][ff])*1000:.1f}',f'{v["body_to_target_deg"]["rms"]:.3f}',f'{v["residual_all_norm_N"]["rms"]:.6f}'])
  ax.axvspan(5,13,color='gray',alpha=.1,label='Fixed diagnostic focus');ax.axvline(8.72,ls=':',color='gray');ax.set(xlabel='Physical time (s)',ylabel='Signed wheel-centre cross Y (mm)',xlim=(0,32.5));ax.grid(alpha=.2);ax.legend(loc='lower right')
  tax=f.add_axes([.07,.30,.87,.13]);tax.axis('off');tab=tax.table(cellText=table,colLabels=['Native case','Whole cross peak\n(mm)','Focus cross speed\npeak(mm/s)','Focus body→target\nRMS(deg)','5ms COM force\nclosure RMS(N)'],cellLoc='center',loc='center');tab.auto_set_font_size(False);tab.set_fontsize(9);tab.scale(1,1.7)
  notes=['Saved Gazebo/DART recordings only: same LQR + momentum observer + inferred-contact feedforward and native preview.',
   'One starting phase −1 rad, free heading, +X1.2 m at .06 m/s. Flat/ramp/bank share10mm physical mesh.',
   'Bank cross-grade reaches6° on the centreline; its twisted off-centre surface is not globally limited to6°.',
   'No terrain holes/rocks were added. Existing hemisphere seam remains. All3native I109 runs passed12application checks.',
   'Focus5–13s and whole0–32.5s were fixed before these reductions; this is posthoc diagnosis, not a new controller trial.',
   'At7s, active belt A requests motion compatible with down-bank translation; at8.72s both belt commands are zero.',
   'Earlier command history matters: zero belt command at the peak cannot rule out its contribution during onset.']
  f.text(.06,.25,'\n'.join(notes),va='top',size=10,linespacing=1.55);emit(out,f,1)
  f,axs=plt.subplots(4,1,figsize=(11.69,8.27),sharex=True)
  axs[0].plot(t,c['y']*1000,label='Wheel centre Y',color=COLORS[0]);axs[0].set_ylabel('Cross position\n(mm)')
  axs[1].plot(t,c['vy']*1000,label='Wheel centre',color=COLORS[0]);axs[1].plot(t,b['COM_velocity'][:,1]*1000,label='Whole-robot COM',color=COLORS[1]);axs[1].set_ylabel('Cross velocity\n(mm/s)')
  for key,label,color in [('pressure_normal','Mean pressure facet',COLORS[0]),('mean_intrinsic_normal','Mean wrench intrinsic',COLORS[1]),('observer_intrinsic_normal','Observer intrinsic',COLORS[2]),('controller_normal','Controller used',COLORS[3])]:axs[2].plot(th,angle_y(h[key]),label=label,color=color,lw=1.2)
  axs[2].set_ylabel('Signed normal\nY/Z angle(deg)')
  axs[3].plot(t,c['desired_cross_lean_deg'],label='Desired body-up',color=COLORS[3]);axs[3].plot(t,c['actual_cross_lean_deg'],label='Actual body-up',color=COLORS[0]);axs[3].set_ylabel('Signed body-up\nY/Z angle(deg)');axs[3].set_xlabel('Physical time (s)')
  for ax in axs:decorate(ax);ax.legend(loc='upper right',ncol=2)
  f.suptitle('Bank entry: motion, contact-normal pipeline and intended lean',size=15,weight='bold');f.text(.075,.025,'Dashed7s: active belt-A command; dotted8.72s: cross-error peak. Desired body-up intentionally opposes horizontal contact normal.\nNormal→target angle is not tracking error; actual body→target is. Completed force/normal samples align to the next control state.',size=9.5);f.tight_layout(rect=(.02,.075,.99,.95));emit(out,f,2,'aligned_bank_diagnostic')
  f,axs=plt.subplots(3,1,figsize=(11.69,8.27),sharex=True)
  for key,label,color in [('COM_position','Whole-robot COM',COLORS[1])]:axs[0].plot(t,(b[key][:,1]-b[key][anchor,1])*1000,label=label,color=color)
  axs[0].plot(t,(c['y']-c['y'][anchor])*1000,label='Wheel centre',color=COLORS[0]);rel=b['COM_position'][:,1]*-1+c['y'];axs[0].plot(t,(rel-rel[anchor])*1000,label='Wheel centre minus COM',color=COLORS[2]);axs[0].set_ylabel('Y displacement\nfrom5s(mm)')
  axs[1].plot(th,h['force_all'][:,1],label='Signed contact force Y',color=COLORS[0]);axs[1].plot(th,b['COM_required_force'][:,1],label='Whole-COM momentum rate Y',color=COLORS[1],ls='--');axs[1].set_ylabel('Force(N)')
  axs[2].plot(th,np.linalg.norm(b['residual_all'],axis=1),label='All signed rows',color=COLORS[0]);axs[2].plot(th,np.linalg.norm(b['residual_native'],axis=1),label='Native force-row mask only',color=COLORS[3]);axs[2].set_ylabel('5ms Newton\nresidual norm(N)');axs[2].set_xlabel('Physical time(s)')
  for ax in axs:decorate(ax);ax.legend(loc='upper right',ncol=3)
  v=ir['cases']['bank_N']['windows']['focus'];f.suptitle('Use the whole COM for force balance; the wheel centre also moves relative to it',size=14,weight='bold');f.text(.075,.025,f'All signed force closure RMS{v["residual_all_norm_N"]["rms"]:.6f}N; max{v["residual_all_norm_N"]["max_abs"]:.6f}N. Native-mask RMS{v["residual_native_norm_N"]["rms"]:.4f}N.\nZero-normal rows can still carry tangent force; removing them spoils closure. Displacement decomposition is an identity, not a cause percentage.',size=9.5);f.tight_layout(rect=(.02,.08,.99,.95));emit(out,f,3)
  f,axs=plt.subplots(3,1,figsize=(11.69,8.27),sharex=True)
  for j,label,color in [(3,'Belt A',COLORS[0]),(4,'Belt B',COLORS[1])]:axs[0].plot(t,c['applied'][:,j],label='Applied '+label,color=color);axs[0].plot(t,c['preview_active_target'][:,j],label='Preview target '+label,color=color,ls=':',alpha=.65)
  axs[0].set_ylabel('Belt speed\n(m/s)')
  for j,label,color in [(0,'Joint0',COLORS[0]),(1,'Joint1',COLORS[1]),(2,'Joint2',COLORS[2])]:axs[1].plot(t,c['applied'][:,j],label=label,color=color)
  axs[1].set_ylabel('Applied joint\ntorque(N m)')
  for j,label,color in zip(range(4),['Shell A + rim','Shell B + rim','Belt A','Belt B'],COLORS):axs[2].plot(th,h['pressure_by_family'][:,j],label=label,color=color)
  axs[2].set_ylabel('Physical normal\nload(N)');axs[2].set_xlabel('Physical time(s)')
  for ax in axs:decorate(ax);ax.legend(loc='upper right',ncol=4)
  i7=int(np.argmin(abs(t-7.)));i8=int(np.argmin(abs(t-8.72)));ha=int(np.argmin(abs(th-7.)));a7=c['applied'][i7,3];ja7=c['world_cross_drive_columns'][i7,3];surface=a7*ja7;refa=c['reference_drive'][i7,3];physical_a_load=h['pressure_by_family'][ha,2]
  inferred=c['inferred_loads'][i7,2];assert np.max(abs(c['applied'][i8,3:]))<1e-10
  f.suptitle('Onset7s: the loaded belt A does receive a down-bank-compatible command',size=14,weight='bold');f.text(.075,.030,f'New7s A input{a7:+.5f}m/s; rolling-only reference{refa:+.7f}m/s; inferred A load{inferred:.3f}N.\nA cross surface column{ja7:+.6f} gives translation-only compatible bodyY={-surface:+.5f}m/s (down-bank); body rotation/slip also matter.\nPhysical A pressure mean{physical_a_load:.3f}N is from preceding(6.995,7.000]s; the new7s command acts afterward.\nBoth belts are zero at8.72s; earlier actuation still matters. Balance feedback is not proven unnecessary or wrong-sign.\nTruth load is evaluation-only; same-state normal shadows are sensitivities. No closed-loop fix or unique causal share was tested.',size=9.3);f.tight_layout(rect=(.02,.14,.99,.95));emit(out,f,4)
 save(output/'reading.json',dict(page_manifest=page_manifest,comparison_all_checks_pass=comp['all_checks_pass'],bank_focus=ir['cases']['bank_N']['windows']['focus'],normal_target_qualification='Desired body-up intentionally differs from contact normal; body-to-target angle is tracking error.',video='Existing I109 bank full video, native left panel, physical time8.7s nearest frame; playback is2x.',physics_episodes=0,qa=receipt['qa']))
 save(output/'artifact_manifest.json',dict(files={p.name:bind(p) for p in output.iterdir() if p.is_file()}));print(pdf)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a.output)
