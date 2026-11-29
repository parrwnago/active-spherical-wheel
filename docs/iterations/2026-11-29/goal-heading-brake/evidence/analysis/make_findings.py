"""I104 reading addendum, rendered only from closed reports and plots."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,json,hashlib,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
OLD=ROOT/'results/gap_coordinated_recovery_20261129';JROOT=ROOT/'results/goal_balance_release_20261129'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    fig=plt.figure(figsize=(8.27,11.69),facecolor='white');fig.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    fig.text(.07,.915,'I-104 | Gazebo / DART | Eight path, shaft +0.9 rad, yaw 158 deg | Exact H + goal-only brake',fontsize=8.2,color='#555')
    fig.text(.07,.025,f'One simulation configuration; original performance thresholds retained. | {n}',fontsize=7.7,color='#555');return fig
def para(fig,y,title,body):
    fig.text(.07,y,title,fontsize=10.5,weight='bold',va='top');lines=textwrap.wrap(body,99,break_long_words=False)
    fig.text(.07,y-.024,'\n'.join(lines),fontsize=9.2,linespacing=1.3,va='top');return y-.044-.0146*len(lines)
def table(fig,rect,rows,labels):
    ax=fig.add_axes(rect);ax.axis('off');t=ax.table(cellText=rows,colLabels=labels,colWidths=[.49]+[.51/(len(labels)-1)]*(len(labels)-1),loc='center',cellLoc='left');t.auto_set_font_size(False);t.set_fontsize(8.2);t.scale(1,1.65)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def f(x,scale=1,unit=''):
    return 'not recorded' if x is None or not np.isfinite(x) else f'{x*scale:.3f} {unit}'.strip()
def failtext(score):
    names={'moving_geometric_peak_m':'moving path departure','full_timed_peak_m':'timed-error peak','native_up_peak_deg':'balance-error peak','planar_speed_peak_m_s':'planar-speed peak','final2s_position_speed_balance':'final position/speed/balance','final2s_full_platform_rotation':'final total rotation'}
    return ', '.join(names.get(x['name'],x['name']) for x in score['performance_checks'] if not x['passed']) or 'none'
def main():
    p=argparse.ArgumentParser();p.add_argument('--stage',default='findings_stage01');a=p.parse_args();out=HERE/a.stage;out.mkdir(exist_ok=False)
    paths=dict(report=BASE/'evaluation/completed_stage01/report.json',agreement=BASE/'verification/comparison_stage01/report.json',goal_plot=BASE/'evaluation/completed_stage01/goal.png',full_plot=BASE/'evaluation/completed_stage01/full.png',old_report=OLD/'evaluation/completed_stage01/report.json',Jreport=JROOT/'evaluation/completed_stage01/report.json',feature_receipt=BASE/'feature/frozen_stage01/receipt.json',setup_observation=BASE/'campaign/setup_failure_observation.json',command_conflict=BASE/'analysis/command_conflict_stage01/report.json')
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths.values()},scope='Closed-report reading addendum only; no additional metrics, policy changes or physical runs. Original rejected H/J results retained.'))
    r=json.loads(paths['report'].read_text());agreement=json.loads(paths['agreement'].read_text());old=json.loads(paths['old_report'].read_text());j=json.loads(paths['Jreport'].read_text());conflict=json.loads(paths['command_conflict'].read_text());assert r['iteration']=='I-104'
    scores=r['full_route_used_target'];raw=r['full_route_raw_native_target'];rows=[]
    for label,group,key,scale,unit in [('Moving path departure peak','tracking','moving_geometric_peak_m',1000,'mm'),('Full timed-error peak','tracking','full_timed_peak_m',1000,'mm'),('Full 50 ms acceleration peak','motion','acceleration_50ms_3d_peak_m_s2',1,'m/s2')]:rows.append([label]+[f(scores[a][group][key],scale,unit) for a in ['N','H','K']])
    for label,key,scale,unit in [('Final 2 s max goal distance','goal_distance_m',1000,'mm'),('Final 2 s max XY speed','xy_speed_m_s',1000,'mm/s'),('Final 2 s max total rotation','total_angular_speed_rad_s',180/np.pi,'deg/s')]:rows.append([label]+[f(scores[a]['settling'].get('final2s',{}).get(key,{}).get('maximum'),scale,unit) for a in ['N','H','K']])
    with PdfPages(out/'I104-goal-heading-brake-findings.pdf') as pdf:
        fig=page('The heading brake helps but does not settle',1)
        y=para(fig,.875,'Keep the useful moving policy; add a missing task at rest','K retains exact I-99 H, including its persistent 0.2 s normal filter and bounded gap lean transfer. It does not include the rejected J release. After H has activated and planned stop intent persists for 0.25 s, K latches the current heading and ramps a small reaction-shell torque over 0.5 s. Spinning a free shell reacts on the platform in the opposite direction; its near-vertical axis provides yaw braking. The goal is to stop further heading motion, not turn toward the path. P=0.2, damping=0.06, wrapped error capped at 0.5 rad; total shell torque is capped at 0.15 Nm and horizontal reaction at 0.05 Nm.')
        table(fig,[.07,.475,.86,.26],rows,['Measure','Native N','Persistent H','Goal brake K'])
        y=para(fig,.43,'Observed outcome under unchanged performance rules','Declared goal-policy validity: used '+str(r['declared_goal_policy_validity']['used_target']['valid'])+', raw '+str(r['declared_goal_policy_validity']['raw_current_native_target']['valid'])+'. Actual used-target failures for K: '+failtext(scores['K'])+'. Raw current-state native-target failures: '+failtext(raw['K'])+'. The required final two seconds retain 20 mm goal distance, 0.02 m/s XY speed, 2 deg target-up error, 15 deg absolute tilt and 0.05 rad/s total platform rotation. Completing 133 s without a fall does not by itself satisfy these conditions.')
        y=para(fig,y,'Keep the rejected alternative visible','I-103 J reduced the normal-filter time constant to zero at rest. It preserved H moving history but worsened the final-window maxima: 45.726 to 103.588 mm goal distance and 90.387 to 123.687 deg/s total rotation. K was prospectively amended to use H rather than J before its physical run. It tests a distinct goal-only heading action; it does not erase J or the original H prefix regressions.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_1.png',dpi=120);plt.close(fig)
        fig=page('The heading ledger is intentionally nonzero',2)
        y=para(fig,.875,'Where the added command enters','The helper runs after original drive synchronization and before native unloading fade and final clipping. Its command is recorded separately as the actual heading component. Native desired posture, normal consumers, joint-rate references, LQR gain/error, inferred-contact update, rolling/support feedforward, preview and caps retain H behavior. The original initial-heading latch is not changed. Native heading error is retained separately; active goal diagnostics report the actual new target/error after ramp becomes nonzero.')
        y=para(fig,y,'Native free-heading evidence and policy validity are different','The original I-91 native-only integrity rule requires a zero heading command. K truthfully fails that free-heading condition when the helper acts; it cannot be labelled identical free-heading-native evidence. The result-owned declared-policy guard independently validates the allowed goal action and exact pre-effect H history. The 12 performance thresholds are evaluated unchanged under both used and raw target interpretations. Historical native-only validity and declared goal-policy validity must be read separately.')
        y=para(fig,y,'What the torque limits do not guarantee','The helper selects inferred unloaded shells using the original at-most-5% load rule and requires a vertical axis component of at least 0.12, plus positive total inferred load. If support inference is wrong, the assumed reaction wheel may actually be loaded. Horizontal torque is bounded but coupled balance motion may still grow. The quintic smooths entry only: later free-shell or lever switches can redistribute torque abruptly. There is no shell speed or angular-momentum governor; finite motor torque does not establish indefinite yaw authority, passivity or stability. Total platform rotation, rather than world-Z spin alone, remains the stopping requirement.')
        y=para(fig,y,'Scope and evidence','An initial copied-parent route-path setup failed before any workspace, plant or command; its path-only correction and retry are preserved. Only the later recording is the scientific comparison; physical completion and gate success are separate. This is one new +0.9 rad eight-path recording, compared with sealed N/H. The existing gap-prefix failures remain part of the record; no all-phase or broad-terrain deployment is established by a goal-only result. Independent closed-report agreement and raw command ledgers accompany the comparison. Appended plots show the complete route and goal window; the 50 ms acceleration metric measures root-velocity change, not instantaneous motor force.')
        for title,path in [('Earlier H/J findings',JROOT/'analysis/findings_stage01/I99-I103-gap-and-goal-findings.pdf'),('I-104 recorded videos',BASE/'publication/README.md')]:fig.text(.07,y,title,fontsize=9.2,color='#155a8a',url=path.resolve().as_uri());y-=.025
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_2.png',dpi=120);plt.close(fig)
        fig=page('Two motor objectives compete at the goal',3)
        y=para(fig,.875,'The free shells need to spin up to brake the body','K accelerates free shells as intended, but the unchanged LQR still tracks zero shell-rate references at the goal. A separately registered posthoc audit decomposes the actual K command on the same observed state. The joint-rate part of native LQR opposes the goal helper on all 1,949 evaluated shell-A rows and 1,764 of 1,806 shell-B rows (inferred free and helper magnitude above 1e-6 Nm). This is an observed command conflict, not a measurement of independent causal cancellation.')
        selected=[s for s in conflict['snapshots'] if any(abs(s['time_s']-t)<1e-7 for t in [124,125,131,133])]
        cr=[]
        for s in selected:
            cr.append([f(s['time_s'],unit='s')]+[f(s[k][1],unit='Nm') for k in ['native_LQR_joint_rate_block','post_sync','helper','applied']])
        ax=fig.add_axes([.07,.53,.86,.20]);ax.axis('off');tt=ax.table(cellText=cr,colLabels=['Time','LQR rate block','Native after sync','Goal helper','Applied shell A'],colWidths=[.11,.22,.24,.20,.23],loc='center',cellLoc='left');tt.auto_set_font_size(False);tt.set_fontsize(8.1);tt.scale(1,1.8)
        for (row,column),cell in tt.get_celld().items():
            cell.set_edgecolor('#d0d8dd')
            if row==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
        y=para(fig,.49,'Read the complete ledger, not one large term','At 124 s both shell references are zero and measured shell rates are about -5.986 rad/s. Each own shell-rate term contributes +0.07624 Nm; the combined joint-rate block contributes +0.06807 Nm, while all native LQR terms together contribute +0.03538 Nm. The goal helper requests -0.03670 Nm, leaving about -0.001322 Nm actually applied, without clipping. Other feedback terms and later preview preparation also contribute; the table therefore shows native command after synchronization as well as the rate block.')
        y=para(fig,y,'What follows from this finding','The native shell-rate objective and reaction-wheel task are competing in this tested history. It does not follow that all rotor damping should be removed: the same gains also participate in balance and support transfer. No alternative reference or feedback change is implemented by this audit. Shell-A speed reaches 10.675 rad/s and shell B 6.517 rad/s; the helper torque cap is not a shell-momentum constraint. A successor would need a separately defined balance-preserving coordination rule and comparison.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_3.png',dpi=120);plt.close(fig)
        for key in ['goal_plot','full_plot']:
            fig=plt.figure(figsize=(11,12));ax=fig.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(paths[key]));ax.axis('off');pdf.savefig(fig);plt.close(fig)
        pdf.infodict()['Title']='I104: goal-only heading brake, unchanged performance requirements'
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(out/'I104-goal-heading-brake-findings.pdf')
if __name__=='__main__':main()
