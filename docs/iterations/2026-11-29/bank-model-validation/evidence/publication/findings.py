"""I112 fixed all-condition model-reading PDF, no new motion/video or model changes."""
from pathlib import Path
import argparse,hashlib,json,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'registered_stage01/registration.json'
def bind(p):return dict(bytes=Path(p).stat().st_size,sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())
def save(p,x):
 with Path(p).open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def register():
 REG.parent.mkdir(exist_ok=False);paths=[Path(__file__),HERE/'plan.json',BASE/'evaluation/definitions.json',BASE/'protocol/design_scope.json'];save(REG,dict(sources={str(p.relative_to(ROOT)):bind(p) for p in paths},new_prediction_outcomes_opened=False,scope='Fixedallconditionreadingplan; no newmodel/performancegates orvideo.'))
 for p in paths:q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
def main(a):
 reg=json.loads(REG.read_text())
 for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
 out=a.output.resolve();out.mkdir(exist_ok=False);signals=a.report.with_name('signals.npz');save(out/'registered_before_reports.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for p in [a.report,signals,a.comparison]},scope='Explanatory figures from closedreports, notnewacceptance; sourcePNGpages are notPDF rasterizations.'));r=json.loads(a.report.read_text());comparison=json.loads(a.comparison.read_text());assert comparison['all_agree'];conditions=r['conditions'];order=['flat_N__short','bank_N__short','flat_N__long','bank_N__long'];pdf=out/'I112-bank-model-validation.pdf'
 with np.load(signals,allow_pickle=False) as z:s={k:z[k].copy() for k in z.files}
 plt.rcParams.update({'font.size':9,'pdf.fonttype':42});pages=[]
 def fmt(x):return 'invalid' if x is None else f'{x:.4g}'
 def page(title):f=plt.figure(figsize=(11.69,8.27));f.text(.04,.95,title,size=16,weight='bold');return f
 def emit(writer,f,i,name=None):writer.savefig(f);f.savefig(out/f'page_{i}.png',dpi=160);pages.append(f'page_{i}.png');f.savefig(out/(name+'.png'),dpi=180) if name else None;plt.close(f)
 with PdfPages(pdf) as writer:
  f=page('I-112: can the unchanged inferred-plane model reproduce recorded motion?');rows=[]
  for key in order:
   q=conditions[key];rows.append([key.replace('_N__',' / '),str(q['rows'])+'/'+str(q['expected_rows']),*[(fmt(q[m]['error']['rms'])+' / '+fmt(q[m]['nochange_error']['rms'])) for m in ['root_velocity','COM_velocity','world_angular_velocity']],fmt(q['up_direction_error_deg']['rms'])+' / '+fmt(q['up_direction_error_deg']['maximum']),q['status']])
  ax=f.add_axes([.04,.59,.92,.26]);ax.axis('off');tab=ax.table(cellText=rows,colLabels=['Map / horizon','Forecasts','Root err/baseline\nRMS(m/s)','COM err/baseline\nRMS(m/s)','Angular err/baseline\nRMS(rad/s)','Up error\nRMS/max(deg)','Status'],cellLoc='center',loc='center',colWidths=[.15,.09,.16,.16,.17,.16,.11]);tab.auto_set_font_size(False);tab.set_fontsize(8.6);tab.scale(1,2.0)
  text=[f'Overall supplied-state model screen: {r["overall_status"]}. Every map/horizon condition is retained.',
   'Existing native flat and bank recordings; no new Gazebo episodes, controller, planner, gains or sensor changes.',
   'Short: every5ms start5–19s (2801/map), predict5ms. Long: every50ms (281/map), predict.5s with100fine nodes.',
   'The private MuJoCo model receives only initial measured state/inferred plane/load/friction plus the recorded future INPUT sequence.',
   'This is conditional plant validation, not an online forecast of future controller outputs. No future measured-state/normal resets.',
   'The fitted plane stays fixed. Original transition resets integration/warmstart at its OWN predicted state every5ms.',
   'Velocity/angular increment errors must satisfy20%RMS and35%max relative rules with fixed engineering floors.',
   'Informative groups must also beat constant-velocity/rate by20%; quiet groups are INCONCLUSIVE, never automatic passes.',
   'All accuracy/integrity failures take precedence. Calibration misses/contact transitions never justify excluding a start.',
   'An apparent PASS is not a derivative, optimizer, contact stability or hardware certificate. A failure stops the conditional next step.']
  f.text(.05,.53,'\n'.join(text),size=10,va='top',linespacing=1.65);emit(writer,f,1)
  for number,mode in [(2,'short'),(3,'long')]:
   f,axs=plt.subplots(3,2,figsize=(11.69,8.27),sharex=True)
   for col,case in enumerate(['flat_N','bank_N']):
    key=case+'__'+mode;q=conditions[key];t=s[key+'__time_s']
    for ax,metric in zip(axs[:,col],['root_velocity','COM_velocity','world_angular_velocity']):
     error=s[key+'__'+metric+'_error'][:,-1];baseline=s[key+'__'+metric+'_actual_increment'][:,-1];ax.plot(t,np.linalg.norm(error,axis=1),label='Prediction error norm',lw=1);ax.plot(t,np.linalg.norm(baseline,axis=1),label='Constant-rate error norm',lw=.7,alpha=.65)
     if metric!='world_angular_velocity':ax.plot(t,error[:,1],label='Signed Y error',lw=.7,alpha=.8)
     ax.axhline(q[metric]['max_error_limit'],color='black',ls=':',lw=.8,label='Allowed global max');ax.set_ylabel(metric.replace('_',' ')+'\n'+('rad/s' if metric=='world_angular_velocity' else 'm/s'));ax.grid(alpha=.2);ax.set_xlim(5,19);ax.legend(fontsize=7,loc='upper right')
    axs[0,col].set_title(case.replace('_N','')+' / '+mode+' / '+q['status']);axs[-1,col].set_xlabel('Recorded forecast start time(s)')
   f.suptitle(('5ms endpoints: all dense starts' if mode=='short' else '.5s endpoints: all fixed50ms-stride starts'),size=15,weight='bold');f.text(.055,.025,'Error is predicted increment minus actual increment. Constant velocity/rate predicts zero dynamic increment.\nWorld angular velocities use each state’s own body orientation; whole COM includes internal-joint/body motion.',size=9);f.tight_layout(rect=(.01,.075,.99,.95));emit(writer,f,number,mode+'_endpoint_errors')
  f=page('Long forecasts: endpoint agreement cannot hide a poor interior trajectory');rows=[]
  for key in ['flat_N__long','bank_N__long']:
   q=conditions[key]
   for metric,units in [('root_velocity_error','m/s'),('COM_velocity_error','m/s'),('world_angular_velocity_error','rad/s'),('up_direction_error_deg','deg'),('cross_position_error_m','m')]:
    endpoint=q[metric.removesuffix('_error')]['error'] if metric in ['root_velocity_error','COM_velocity_error','world_angular_velocity_error'] else q[metric];worst=q['interior'][metric+'_worst_per_start'];rows.append([key.split('__')[0],metric,units,fmt(endpoint['maximum']),fmt(worst['maximum'])])
  ax=f.add_axes([.04,.43,.92,.43]);ax.axis('off');tab=ax.table(cellText=rows,colLabels=['Map','Metric','Units','Endpoint max','Worst interior max'],cellLoc='left',loc='center',colWidths=[.15,.40,.10,.175,.175]);tab.auto_set_font_size(False);tab.set_fontsize(9);tab.scale(1,1.5)
  text=['Worst interior covers ALL100future5ms nodes, not a selected event or a new variable-horizon acceptance rule.',
   'Long cross-position5mmRMS/15mmmax is a separate descriptive screen and cannot rescue dynamic-model failure.',
   'Root centre and whole COM are different signals; balancing can move the root relative to the COM.',
   'Contact families use names. Private last-solve contact loads and preceding Gazebo1ms pressure are distinct solver quantities.',
   'Calibration residual/bracket/fit rates are diagnostics; normal-load fitting does not validate tangential forces or contact transitions.',
   'No favorable map/horizon subset rescues a failed overall screen; no gain redesign or planner is performed here.',
   'SourcePNGpages are directfigure previews. PDF structure/page count is checked separately; no PDF-rasterization claim.']
  f.text(.05,.36,'\n'.join(text),va='top',size=10,linespacing=1.6);emit(writer,f,4)
 save(out/'reading.json',dict(overall_status=r['overall_status'],conditions={k:conditions[k]['status'] for k in order},page_previews=pages,new_Gazebo_episodes=0,planner_or_gain_redesign=False,qa='DirectfigurePNGpreviews, not PDF rasterization.'));save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(pdf)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--report',type=Path);p.add_argument('--comparison',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else main(a)
