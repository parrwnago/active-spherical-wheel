"""Later reading-summary generator; not registered physical/controller source.
No simulation or metric recomputation. Summarizes closed I108 reports only.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2);f.write('\n')
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--primary',type=Path,required=True);ap.add_argument('--independent',type=Path,required=True);ap.add_argument('--comparison',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 inputs=[a.primary,a.independent,a.comparison];save(a.output/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p):binding(p) for p in inputs},scope='Later display/reading source; not executed plant/controller or new metric/gate.'))
 p=json.loads(a.primary.read_text());v=json.loads(a.independent.read_text());c=json.loads(a.comparison.read_text());assert c['all_agree'] and set(p['arms'])==set(v['arms'])=={'N','S'};pdf=a.output/'I108-belt-handoff-findings.pdf'
 def page(title):
  fig=plt.figure(figsize=(8.27,11.69));fig.patch.set_facecolor('white');fig.text(.07,.95,title,size=17,weight='bold');return fig
 with PdfPages(pdf) as out:
  fig=page('I-108: continuous belt preparation and takeover')
  lines=['One fixed native/S straight-path comparison; no default promotion.',
    'Gazebo Harmonic / DART; initial shaft -1 rad, yaw113 deg;45s.',
    'Same native LQR, momentum observer, inferred contacts and120ms preview.',
    'Same torque caps1.5/.6/.6Nm; belt operating caps.6/.6m/s.',
    'Policy begins20s and continues through45s; no24s restoration.',
    'Only final belt-B output changes; actual input reaches plant/mirror/observer.',
    'Matching from native preview; load weight moves over120ms, never resets',
    'on support chatter. Final B step is bounded to.015m/s per5ms.',
    '3m/s2 is a numerical command-slew assumption, not measured motor capacity.',
    'Recorded state precedes newly emitted command; terminal command unheld.']
  fig.text(.07,.90,'\n'.join(lines),size=10,va='top',linespacing=1.45)
  rows=[]
  def metric(label,window,key,scale=1):
   rows.append([label,*[f"{p['arms'][arm]['windows'][window][key]['maximum']*scale:.4g}" for arm in ['N','S']]])
  metric('Event path peak (mm)','event','geometric_error_m',1000)
  rows.append(['B speed step,20–45held (m/s)',*[f"{p['arms'][arm]['policy_ledger']['enabled_clock_held_B_step_max_m_s']:.6f}" for arm in ['N','S']]])
  metric('Whole acceleration peak (m/s2)','full','acceleration_50ms_3d_m_s2')
  metric('Whole tilt peak (deg)','full','absolute_tilt_deg')
  metric('Whole angular speed peak (rad/s)','full','total_angular_speed_rad_s')
  metric('Final2s goal max (mm)','final','goal_distance_m',1000)
  metric('Final2s XY speed max (mm/s)','final','xy_speed_m_s',1000)
  metric('Final2s angular speed max (rad/s)','final','total_angular_speed_rad_s')
  ax=fig.add_axes([.07,.34,.86,.25]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Recorded measure','N native','S candidate'],cellLoc='left',loc='center',colWidths=[.65,.175,.175]);table.auto_set_font_size(False);table.set_fontsize(10);table.scale(1,1.6)
  verdict='All paired continuation checks pass' if p['paired_continuation_passed'] else 'Paired continuation checks fail'
  failed=[r['name'] for r in p['paired_continuation'] if not r['passed']]
  fig.text(.07,.28,verdict,size=12,weight='bold');fig.text(.07,.245,'Failed paired checks:\n'+('\n'.join(failed) if failed else 'None'),size=10,va='top')
  fig.text(.07,.06,'This is one diagnostic case. Reduced command steps alone do not establish\nbetter tracking, stable generic contact transfer or hardware suitability.',size=10)
  out.savefig(fig);plt.close(fig)
  fig=page('Keep performance and evidence validity separate')
  rows=[]
  for acheck,bcheck in zip(p['arms']['N']['strict_I91']['performance_checks'],p['arms']['S']['strict_I91']['performance_checks']):
   assert acheck['name']==bcheck['name'];rows.append([acheck['name'],'PASS' if acheck['passed'] else 'FAIL','PASS' if bcheck['passed'] else 'FAIL'])
  ax=fig.add_axes([.07,.51,.86,.36]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Unchanged I91 performance check','N','S'],cellLoc='left',loc='center',colWidths=[.76,.12,.12]);table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,1.7)
  facts=[f"Independent comparison: {c['comparisons']} report fields agree.",f"Maximum numeric discrepancy: {c['maximum_numeric_discrepancy']:.3g}.",
   'N reproduces all79 original baseline fields; all79 match before20s.',
   'Physical state, observer and prior input agree through20s.',
   'Native feedback INPUT routing remains verified in both arms.',
   'Original native OUTPUT policy is unchanged for N and changed for S.',
   'S has separately checked declared-policy validity; it is not native control.',
   'All12 original performance thresholds remain unchanged.',
   'One trial per arm; no tuning sweep and no automatic global adoption.',
   'Full45s2x and20–24s1x video windows were fixed before physics.']
  fig.text(.07,.45,'\n'.join(facts),size=11,va='top',linespacing=1.6);fig.text(.07,.08,'Later summary source only. Numeric reports, source registrations, failed\nsetup stages and raw rollouts remain authoritative.',size=10)
  out.savefig(fig);plt.close(fig)
  for image in ['event.png','full.png']:
   file=a.primary.parent/image
   if file.exists():
    fig=page('Recorded comparison: '+image[:-4]);ax=fig.add_axes([.03,.03,.94,.88]);ax.imshow(plt.imread(file));ax.axis('off');out.savefig(fig);plt.close(fig)
 save(a.output/'artifact_manifest.json',{f.name:binding(f) for f in a.output.iterdir() if f.is_file()});print(str(pdf))
if __name__=='__main__':main()
