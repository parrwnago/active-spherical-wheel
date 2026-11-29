"""Closed-report reading copy of I99 gap coordination and I103 goal release."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;OLD=ROOT/'results/gap_coordinated_recovery_20261129'
def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    fig=plt.figure(figsize=(8.27,11.69),facecolor='white');fig.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    fig.text(.07,.915,'I-99 / I-103 | 29 November 2026 | Gazebo / DART | Eight path, shaft +0.9 rad, yaw 158 deg',fontsize=8.1,color='#555')
    fig.text(.07,.025,f'Closed simulation evidence; selected native baseline retained, repository defaults unchanged. | {n}',fontsize=7.7,color='#555');return fig

def para(fig,y,title,body):
    fig.text(.07,y,title,fontsize=10.5,weight='bold',va='top');lines=textwrap.wrap(body,99,break_long_words=False)
    fig.text(.07,y-.024,'\n'.join(lines),fontsize=9.2,linespacing=1.3,va='top');return y-.044-.0146*len(lines)
def table(fig,rect,rows,labels):
    ax=fig.add_axes(rect);ax.axis('off');widths=[.49]+[.51/(len(labels)-1)]*(len(labels)-1);t=ax.table(cellText=rows,colLabels=labels,colWidths=widths,loc='center',cellLoc='left');t.auto_set_font_size(False);t.set_fontsize(8.1);t.scale(1,1.65)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def failed(score):
    names={'complete_no_physical_failure':'recording completion','moving_geometric_peak_m':'moving path departure','full_timed_peak_m':'timed error peak','native_up_peak_deg':'target-relative balance peak','absolute_tilt_peak_deg':'absolute tilt peak','planar_speed_peak_m_s':'planar speed peak','final2s_position_speed_balance':'final position/speed/balance hold','final2s_full_platform_rotation':'final full-platform rotation hold'}
    return ', '.join(names.get(x['name'],x['name']) for x in score['performance_checks'] if not x['passed']) or 'none'
def f(x,scale=1,unit=''):return f'{x*scale:.3f} {unit}'.strip()

def main():
    out=HERE/'findings_stage01';out.mkdir(exist_ok=False)
    paths=dict(old_report=OLD/'evaluation/completed_stage01/report.json',old_agreement=OLD/'verification/comparison_stage01/report.json',report=BASE/'evaluation/completed_stage01/report.json',agreement=BASE/'verification/comparison_stage01/report.json',audit=BASE/'verification/completed_stage01/report.json',prefix_plot=OLD/'evaluation/completed_stage01/prefix.png',goal_plot=BASE/'evaluation/completed_stage01/goal.png',full_plot=BASE/'evaluation/completed_stage01/full.png')
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=binding(Path(__file__)),inputs={str(p.relative_to(ROOT)):binding(p) for p in paths.values()},scope='Posthoc reading copy of closed primary/independent reports and plots; no new scoring rules, simulations or adoption criteria.'))
    old=json.loads(paths['old_report'].read_text());agreement=json.loads(paths['old_agreement'].read_text());r=json.loads(paths['report'].read_text());newagree=json.loads(paths['agreement'].read_text());audit=json.loads(paths['audit'].read_text());assert old['iteration']=='I-99' and r['iteration']=='I-103'
    p=old['prefix'];scores=r['full_route_used_target'];rawscores=r['full_route_raw_native_target'];ja=audit['feature_audits']['J'];labels=['Measure','Native N','Posture G','Coordinated H']
    rows=[['Longest 25-40 s stall']+[f(p[a]['longest_stall_s'],unit='s') for a in ['N','G','H']]]
    for label,window,key,scale,unit in [('25-40 s timed-error peak','local','timed_error_m',1000,'mm'),('0-45 s absolute tilt peak','whole','absolute_tilt_deg',1,'deg'),('0-45 s 50 ms acceleration peak','whole','acceleration_50ms_3d_m_s2',1,'m/s2'),('0-45 s angular-speed peak','whole','total_angular_speed_rad_s',180/np.pi,'deg/s')]:rows.append([label]+[f(p[a]['windows'][window][key]['maximum'],scale,unit) for a in ['N','G','H']])
    rows.append(['Timed error at 45 s']+[f(p[a]['end']['timed_error_m'],1000,'mm') for a in ['N','G','H']])
    full=[]
    for label,group,key,scale,unit in [('Moving path departure peak','tracking','moving_geometric_peak_m',1000,'mm'),('Full timed-error peak','tracking','full_timed_peak_m',1000,'mm'),('Full 50 ms acceleration peak','motion','acceleration_50ms_3d_peak_m_s2',1,'m/s2'),('Full planar-speed peak','motion','planar_speed_peak_m_s',1,'m/s'),('Full balance peak: USED target','attitude','native_up_peak_deg',1,'deg')]:full.append([label]+[f(scores[a][group][key],scale,unit) for a in ['N','H','J']])
    full.append(['Full balance peak: RAW native target']+[f(rawscores[a]['attitude']['native_up_peak_deg'],unit='deg') for a in ['N','H','J']])
    for label,key,scale,unit in [('Final 2 s max goal distance','goal_distance_m',1000,'mm'),('Final 2 s max XY speed','xy_speed_m_s',1000,'mm/s'),('Final 2 s max total angular speed','total_angular_speed_rad_s',180/np.pi,'deg/s')]:full.append([label]+[f(scores[a]['settling']['final2s'][key]['maximum'],scale,unit) for a in ['N','H','J']])
    with PdfPages(out/'I99-I103-gap-and-goal-findings.pdf') as pdf:
        fig=page('The gap transfer helps; acceptance is stricter',1)
        y=para(fig,.875,'What each candidate changes','N is the selected native LQR, momentum observer, inferred-contact feedforward and 120 ms geometric preview. G adds a slow, bounded lean transfer after an observed two-rim stall. H retains that exact G state machine and adds a 0.2 s control-normal filter after the first transfer. The same conditioned direction feeds desired posture and static support torque. The observer, contact locator, gain phase, rolling feedforward, preview plane and vertical velocity rule keep their native inputs.')
        table(fig,[.07,.47,.86,.25],rows,labels)
        y=para(fig,.43,'The transfer still works, with smaller later jerks','H reduces the stalled interval from '+rows[0][1]+' to '+rows[0][3]+'. The timed-error peak falls from '+rows[1][1]+' to '+rows[1][3]+'. Relative to G, H lowers whole-prefix acceleration and angular speed. This is real motion improvement in this one configuration, with original torque caps and 0.60 m/s operating belt caps.')
        y=para(fig,y,'Why H is still not adopted','The original I-95 prefix gates remain unchanged and fail tilt, error at 45 s, acceleration and angular speed. I-99 prospectively allows an absolute 15 deg tilt instead of the old paired 10.377 deg limit, because the unloaded-rim native target can request about 11 deg. Under that separate declared screen H still fails error at 45 s, acceleration and angular speed. G is not retroactively accepted. A completed recording is not an accepted controller.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_1.png',dpi=120);plt.close(fig)
        fig=page('Releasing the filter worsens this finish',2)
        table(fig,[.07,.475,.86,.37],full,['Measure','Native N','Persistent H','Goal-release J'])
        y=para(fig,.43,'A goal/rest policy, with the moving history preserved','J uses exact H until stop intent persists for 0.25 s: planned speed at most 0.005 m/s, planned acceleration at most 1e-12 m/s2, and no active G shift. It then reduces the normal-filter time constant from 0.2 s to zero with a 0.5 s quintic transition, followed by exact raw-normal control until explicit reset. No gains, yaw helper, drive boost or input caps change. The first release is '+f(ja['first_release_s'],unit='s')+' and completes at '+f(ja['completed_release_s'],unit='s')+'.')
        y=para(fig,y,'Original full-route requirements remain in force','J retains H moving performance but increases the final-window goal, speed and rotation maxima. All 12 original I-91 performance checks are evaluated with the actual used target and, separately, the raw current-state native target. For J, used-target failures are: '+failed(scores['J'])+'. Raw-target failures are: '+failed(rawscores['J'])+'. A settled finish requires all final 401 samples to meet 20 mm goal error, 0.02 m/s XY speed, 2 deg target-up error, 15 deg absolute tilt and 0.05 rad/s total rotation.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_2.png',dpi=120);plt.close(fig)
        fig=page('What this experiment can and cannot establish',3)
        y=para(fig,.875,'Why test release at the goal?','The persistent H filter reduces moving jerks but H later develops substantial motion at the goal. A saved-log audit found raw/control-normal separation up to 2.211 deg and different support torque during 123-133 s. At 123 s the directions nearly agree and the body is already rotating. Thus filter lag is not proven to be the sole cause, and the logs do not prove energy injection. J tests the response to subsequent normal motion at rest; it does not add a terrain sensor or change the momentum observer.')
        y=para(fig,y,'Integrity of the comparison','I-99 includes fresh N/H 133 s recordings and an exact-history G 45 s recording, all exit 0 without reported physical failure. N reproduces all 79 I-91 fields; G reproduces all 79 historical I-95 G fields. Its independent verifier agrees on 1,109 metric scalars, 185 booleans and eight gate vectors (maximum discrepancy 3.55e-15). I-103 adds one J recording and reuses those sealed N/H baselines. Independent J reduction checks normal recurrence, raw/used posture, support torque, total command closure, clipping and exact pre-effect history. Its first changed output must precede physical-state divergence.')
        y=para(fig,y,'Limits and retained unsuccessful work','The 45 s gap-prefix failures remain visible because J changes only the later goal mode. This one +0.9 rad eight-path configuration is not a general off-road validation. A smooth time constant is not a bound on total reference or torque slew and is not a stability or passivity proof. H/J inherited native-input checks mean the declared two-consumer normal change; the gain lookup itself is native. Only J has the 1 ms goal capture, so no paired 1 ms contact-force cause is claimed. Earlier failed development-test comparisons are preserved as setup corrections, not extra passing tests.')
        y=para(fig,y,'Decision and evidence','Selected native baseline retained; repository defaults unchanged. The gap mechanism is promising, but the complete requirement is path following, balance, goal arrival and rotation settling. Keep both failures and improvements in the presentation. Appended pages show the original gap prefix, the goal response and the full physical recording. All metrics are closed-report copies, not video estimates.')
        links=[('I-99 gap video',OLD/'publication/gap_stage01/eight_N_G_H_gap_1x.mp4'),('I-99 full video',OLD/'publication/full_stage01/eight_N_H_full_2x.mp4'),('I-103 media index',BASE/'publication/README.md')]
        for title,path in links:
            fig.text(.07,y,title,fontsize=9.2,color='#155a8a',url=path.resolve().as_uri());y-=.025
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_3.png',dpi=120);plt.close(fig)
        for key in ['prefix_plot','goal_plot','full_plot']:
            fig=plt.figure(figsize=(11,12));ax=fig.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(paths[key]));ax.axis('off');pdf.savefig(fig);plt.close(fig)
        pdf.infodict()['Title']='I99/I103: gap transfer and goal-mode release; complete criteria retained'
    save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(out/'I99-I103-gap-and-goal-findings.pdf')
if __name__=='__main__':main()
