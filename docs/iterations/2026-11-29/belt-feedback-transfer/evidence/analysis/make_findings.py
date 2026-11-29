"""I100 closed-report reading copy; no new scoring rules or physical trials."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    fig=plt.figure(figsize=(8.27,11.69),facecolor='white');fig.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    fig.text(.07,.913,'I-100 | 29 November 2026 | Gazebo / DART | Straight path, shaft -1.0 rad, yaw 113 deg',fontsize=8.4,color='#555')
    fig.text(.07,.025,f'Clock-gated causal probe; selected native baseline retained, repository defaults unchanged. | {n}',fontsize=7.8,color='#555');return fig
def para(fig,y,title,body):
    fig.text(.07,y,title,fontsize=10.5,weight='bold',va='top');lines=textwrap.wrap(body,99,break_long_words=False)
    fig.text(.07,y-.024,'\n'.join(lines),fontsize=9.2,linespacing=1.3,va='top');return y-.044-.0146*len(lines)
def table(fig,rect,rows):
    ax=fig.add_axes(rect);ax.axis('off');t=ax.table(cellText=rows,colLabels=['Measure','Native N','Belt probe Z'],colWidths=[.54,.23,.23],loc='center',cellLoc='left')
    t.auto_set_font_size(False);t.set_fontsize(8.4);t.scale(1,1.65)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def metric(arms,label,window,key,scale=1.,unit='',stat='maximum'):
    return [label]+[f"{arms[a]['windows'][window][key][stat]*scale:.3f} {unit}".strip() for a in ['N','Z']]


def main():
    out=HERE/'findings_stage01';out.mkdir(exist_ok=False)
    inputs=[BASE/'evaluation/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',BASE/'evaluation/completed_stage01/event.png',BASE/'evaluation/completed_stage01/full.png',ROOT/'docs/iterations/2026-11-29/belt-feedback-transfer/README.md']
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Posthoc reading copy of closed reports and plots; no new metric definitions, physics or adoption criteria.'))
    report=json.loads(inputs[0].read_text());agreement=json.loads(inputs[1].read_text());arms=report['arms']
    assert report['iteration']=='I-100' and agreement['all_agree'] and all(report['native_all79_parity'].values())
    first=report['first_difference_s'];nfail=[x['name'] for x in arms['N']['strict_I91']['performance_checks'] if not x['passed']];zfail=[x['name'] for x in arms['Z']['strict_I91']['performance_checks'] if not x['passed']]
    event=[metric(arms,'20-24 s path departure peak','event','geometric_error_m',1000,'mm'),metric(arms,'20-24 s timed-error peak','event','timed_error_m',1000,'mm'),metric(arms,'20-24 s native-up error peak','event','native_up_error_deg',unit='deg'),metric(arms,'20-24 s absolute tilt peak','event','absolute_tilt_deg',unit='deg'),metric(arms,'20-24 s 50 ms acceleration peak','event','acceleration_50ms_3d_m_s2',unit='m/s2'),metric(arms,'20-24 s total angular-speed peak','event','total_angular_speed_rad_s',180/np.pi,'deg/s')]
    full=[metric(arms,'Full path RMS','full','geometric_error_m',1000,'mm',stat='rms'),metric(arms,'Full timed-error RMS','full','timed_error_m',1000,'mm',stat='rms'),metric(arms,'Full 50 ms acceleration peak','full','acceleration_50ms_3d_m_s2',unit='m/s2'),metric(arms,'Full total angular-speed peak','full','total_angular_speed_rad_s',180/np.pi,'deg/s'),metric(arms,'Final 2 s maximum goal distance','final','goal_distance_m',1000,'mm'),metric(arms,'Final 2 s maximum XY speed','final','xy_speed_m_s',1000,'mm/s'),metric(arms,'Final 2 s maximum total rotation','final','total_angular_speed_rad_s',180/np.pi,'deg/s')]
    with PdfPages(out/'I100-belt-feedback-findings.pdf') as pdf:
        fig=page('Belt feedback had a modest causal influence',1)
        y=para(fig,.875,'One branch removed, with the initiating burst retained',
            'In the known straight-path event, remove only belt B\'s LQR feedback contribution during [20.590,21.000) s. Keep the raw -K e ledger and add a separate opposite delta before synchronization. Preserve the observer, current contact inference, all references, gains, joint torques, support/rolling feedforward and final input caps. Incoming-drive preparation stays active. This tests one branch after the earlier shaft/shell reference burst; it does not remove that burst.')
        table(fig,[.07,.48,.86,.24],event)
        y=para(fig,.435,'The large departure remains',
            'The event path peak decreases from '+event[0][1]+' to '+event[0][2]+'. This is a modest improvement, not elimination of the departure. Both complete 45 s recordings include the original goal hold. A changed response establishes a contribution of this feedback branch in the tested history; it does not assign a percentage to belt force, establish contact misassignment as the initiating cause, or show that all lateral belt feedback is wrong.')
        y=para(fig,y,'Actual intervention and timing',
            'The 82-row clock window contains '+str(arms['Z']['feedback_mask_nonzero_rows'])+' nonzero mask rows, first at '+f"{arms['Z']['first_feedback_mask_s']:.3f}"+' s. First changed applied input is '+f"{first['exact_applied']:.3f}"+' s and first physical-state difference '+f"{first['exact_qpos']:.3f}"+' s. The known nonzero interval ends at 20.910 s; maximum removed belt-B feedback is 0.535957 m/s. All 48 nonzero rows have an effective post-sync change. The upstream history through 20.585 s remains exact.')
        y=para(fig,y,'Why the clock mask is not a deployed controller',
            'The time gate was selected to isolate a recorded event, not to detect a future contact transition. Its release could restore a command abruptly. Here the raw belt-B LQR term is already zero at 21 s, so there is no direct nonzero mask-restoration step. Later differences are consequences of changed closed-loop history.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_1.png',dpi=120);plt.close(fig)
        fig=page('Better stopping, still rotating at the goal',2)
        table(fig,[.07,.545,.86,.29],full)
        y=para(fig,.505,'Original full-route criteria remain unmet',
            'N fails moving path peak, final position/speed/balance hold and full-platform rotation. Z passes the first two, but still fails rotation hold. The required limit is 0.05 rad/s, or 2.865 deg/s, throughout the final two seconds. Smaller endpoint error or reduced spin is not an accepted settled stop. Whole-run acceleration is slightly higher in Z; its peak at 29.890 s occurs long after the intervention.')
        y=para(fig,y,'Integrity and independent agreement',
            f"Both scientific runs finish 45 s / 9,001 states with observed exit 0 and no reported physical failure. N reproduces all 79 original I-91 fields. Independent verification agrees on {agreement['comparisons']} report comparisons; maximum numeric discrepancy {agreement['maximum_numeric_discrepancy']:.3g}. Each arm's 4,000 completed 1 ms solves match its held command ledger. Z's inherited native flag is qualified by unchanged native feedback inputs plus the declared separate mask delta, rather than an unchanged total command.")
        y=para(fig,y,'Preservation and practical limits',
            'Original LQR/observer/contact feedforward, 120 ms preview and simulation state inputs remain, with original torque caps and 0.60 m/s operating belts. Twenty focused feature/runner/primary contracts and four separate independent contracts are subsets. A wrong test-filename invocation ran zero tests before correction; an earlier media syntax fix preceded registration. Both setup records are retained.')
        y=para(fig,y,'Decision',
            'Keep the selected baseline and retain this modest causal finding. A contact-triggered successor needs a separate design and regression evidence. Appended plots cover the fixed event/full recording; shading marks the time gate. The 50 ms acceleration metric is root-velocity change, not instantaneous motor force.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_2.png',dpi=120);plt.close(fig)
        for p in inputs[2:4]:
            fig=plt.figure(figsize=(11,12));ax=fig.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(p));ax.axis('off');pdf.savefig(fig);plt.close(fig)
        pdf.infodict()['Title']='I100: modest belt-feedback contribution, no controller adoption'
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()})
    print(out/'I100-belt-feedback-findings.pdf')


if __name__=='__main__':main()
