"""Reading copy of closed I96 reports; no metric reduction or outcome gates."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent


def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')
def page(title,index):
    fig=plt.figure(figsize=(8.27,11.69),facecolor='white')
    fig.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    fig.text(.07,.912,'I-96 | 28 November 2026 | Gazebo / DART | Original eight path, shaft +0.9 rad, yaw 158 deg',fontsize=8.3,color='#555')
    fig.text(.07,.025,f'Descriptive time-gated causal probe; no default promotion or stability claim. | {index}',fontsize=8,color='#555')
    return fig
def para(fig,y,title,body,width=99):
    fig.text(.07,y,title,fontsize=10.6,weight='bold',va='top');y-=.024
    lines=textwrap.wrap(body,width,break_long_words=False)
    fig.text(.07,y,'\n'.join(lines),fontsize=9.2,linespacing=1.3,va='top')
    return y-.0146*len(lines)-.020
def table(fig,rect,rows):
    ax=fig.add_axes(rect);ax.axis('off')
    artist=ax.table(cellText=rows,colLabels=['Measure','Native N','Restricted S'],colWidths=[.54,.23,.23],loc='center',cellLoc='left')
    artist.auto_set_font_size(False);artist.set_fontsize(8.3);artist.scale(1,1.66)
    for (r,c),cell in artist.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def value(arm,window,key,stat='maximum',scale=1.,unit=''):
    metric=arm['windows'][window][key]
    if metric is None:return 'not recorded'
    number=metric[stat]*scale
    formatted=f'{number:.3g}' if 0<abs(number)<.0005 else f'{number:.3f}'
    return f'{formatted} {unit}'.strip()
def row(arms,label,window,key,stat='maximum',scale=1.,unit=''):
    return [label]+[value(arms[a],window,key,stat,scale,unit) for a in ['N','S']]
def failed(arm):
    return [r['name'] for r in arm['strict_I91']['performance_checks'] if not r['passed']]
def check_names(names):
    labels=dict(complete_no_physical_failure='completion',moving_geometric_rms_m='path RMS',
        moving_geometric_peak_m='path peak',moving_timed_rms_m='timed RMS',full_timed_peak_m='timed peak',
        native_up_peak_deg='up peak',native_up_rms_deg='up RMS',absolute_tilt_peak_deg='absolute tilt',
        planar_speed_peak_m_s='XY speed',acceleration_50ms_3d_peak_m_s2='50ms acceleration',
        final2s_position_speed_balance='goal/speed/balance hold',final2s_full_platform_rotation='rotation hold')
    return ', '.join(labels.get(name,name) for name in names) if names else 'none'


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--report',type=Path,default=HERE/'completed_stage01/report.json')
    ap.add_argument('--event-plot',type=Path,default=HERE/'completed_stage01/event.png')
    ap.add_argument('--full-plot',type=Path,default=HERE/'completed_stage01/full.png')
    ap.add_argument('--output',type=Path,default=HERE/'findings_stage02');args=ap.parse_args()
    for key in ['report','event_plot','full_plot','output']:setattr(args,key,getattr(args,key).resolve())
    inputs=[args.report,args.event_plot,args.full_plot,HERE/'definitions.json',HERE.parent/'feature/frozen_stage02/receipt.json']
    out=args.output;out.mkdir(parents=True,exist_ok=False)
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source={str(Path(__file__).relative_to(ROOT)):bind(Path(__file__))},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Presentation of closed primary report and plots only; no recalculation, gate change or new physical evidence.'))
    report=json.loads(args.report.read_text());arms=report['arms'];defs=report['definitions']
    assert report['iteration']=='I-96' and report['decision']=='DESCRIPTIVE_CAUSAL_PROBE_NO_DEFAULT_PROMOTION'
    assert all(report['native_all79_parity'].values())
    full=[row(arms,'Full path RMS','full','geometric_error_m','rms',1000,'mm'),
        row(arms,'Full path departure peak','full','geometric_error_m',scale=1000,unit='mm'),
        row(arms,'Full timed-error RMS','full','timed_error_m','rms',1000,'mm'),
        row(arms,'Full native-up error peak','full','native_up_error_deg',unit='deg'),
        row(arms,'Full absolute tilt peak','full','absolute_tilt_deg',unit='deg'),
        row(arms,'Full 50 ms acceleration peak','full','acceleration_50ms_3d_m_s2',unit='m/s2'),
        row(arms,'Full total angular-speed peak','full','total_angular_speed_rad_s',scale=180/np.pi,unit='deg/s'),
        row(arms,'Final 2 s maximum goal distance','final','goal_distance_m',scale=1000,unit='mm'),
        row(arms,'Final 2 s maximum XY speed','final','xy_speed_m_s',scale=1000,unit='mm/s'),
        row(arms,'Final 2 s maximum native-up error','final','native_up_error_deg',unit='deg'),
        row(arms,'Final 2 s maximum total rotation','final','total_angular_speed_rad_s',scale=180/np.pi,unit='deg/s')]
    event=[row(arms,'Active-window path departure peak','primary','geometric_error_m',scale=1000,unit='mm'),
        row(arms,'Active-window native-up error peak','primary','native_up_error_deg',unit='deg'),
        row(arms,'Event path departure peak','event','geometric_error_m',scale=1000,unit='mm'),
        row(arms,'Event native-up error peak','event','native_up_error_deg',unit='deg'),
        row(arms,'Event absolute tilt peak','event','absolute_tilt_deg',unit='deg'),
        row(arms,'Event 50 ms acceleration peak','event','acceleration_50ms_3d_m_s2',unit='m/s2'),
        row(arms,'Event total angular-speed peak','event','total_angular_speed_rad_s',scale=180/np.pi,unit='deg/s'),
        row(arms,'After-release path departure peak','followup','geometric_error_m',scale=1000,unit='mm')]
    nfail,sfail=failed(arms['N']),failed(arms['S'])
    candidate_complete=arms['S']['rows']==defs['expected_rows']
    completion=('Both recordings cover all 133 s, including the recorded final goal hold.' if candidate_complete else
        'S ends before 133 s. Its metrics use only available recorded states; missing final-window values are not recorded. A partial recording does not establish full-route recovery or settling.')
    first=report['first_difference_s'];firstcmd=first.get('exact_applied');firststate=first.get('exact_qpos')
    change=arms['S']['first_gain_changed_s'];change_text='none' if change is None else f'{change:.3f} s'
    with PdfPages(out/'I96-gain-branch-findings.pdf') as pdf:
        fig=page('Branch restriction worsened the disturbance',1)
        y=para(fig,.875,'One isolated scheduling intervention',
            'Keep the original LQR, momentum observer, inferred-contact feedforward, geometric preparation, gains and input limits. In [101.8,104.2) s, restrict each loaded shell family to existing calibrated samples on the same cos(actual shaft) sign branch. Retain the native phase coordinate, original force weights and ordinary shaft row; belt-family lookup stays native. Interpolate or clamp within the selected branch. The original 133 s route and goal hold are the planned horizon.')
        table(fig,[.07,.455,.86,.265],event)
        y=para(fig,.425,'Read the active window and its release separately',
            'Active window: 101.8-104.2 s. Event: 101.8-106.5 s. After-release window: 104.2-106.5 s. S changes the gain on '+str(arms['S']['gain_changed_rows'])+' recorded rows, first at '+change_text+'. First changed applied input: '+('none' if firstcmd is None else f'{firstcmd:.3f} s')+'; first physical-state difference: '+('none' if firststate is None else f'{firststate:.3f} s')+'. A smaller value in one column is descriptive evidence, not an adoption screen.')
        y=para(fig,y,'What a difference can establish',
            'The restriction changes all non-shaft rows and columns of a selected family gain, including belt-command feedback; it does not isolate a single roll entry. Resulting commands can change later contact and preparation history. A pair difference implicates this lookup intervention in this case. It cannot establish that one reaction-sign coefficient alone caused the original departure, or that the restricted gain is generally stable.')
        y=para(fig,y,'The useful proxy and its limit',
            'cos(shaft)*(K[shellA,roll]+K[shellB,roll]) includes both motor rows and native load weights. It excludes contact/inertial coupling and other feedback terms. Its sign is not a closed-loop stability certificate.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_1.png',dpi=120);plt.close(fig)
        fig=page('Better stopping, worse transient',2)
        fig.text(.07,.882,'\n'.join(textwrap.wrap(completion,105)),fontsize=8.5,va='top',color='#444')
        table(fig,[.07,.475,.86,.365],full)
        y=para(fig,.445,'Original I-91 strict screen, reported separately',
            'N: '+str(arms['N']['strict_I91']['decision'])+'; failed checks: '+check_names(nfail)+'. S: '+str(arms['S']['strict_I91']['decision'])+'; failed checks: '+check_names(sfail)+'. Both pass the original final 2 s stop checks; S adds an acceleration failure. Final rotation means total platform angular speed, not only yaw. S\'s inherited boundary boolean means native references and the declared used-gain map were verified; it does not mean unchanged gain lookup.',width=97)
        y=para(fig,y,'Interpretation and limits',
            'This time-gated probe is not a deployable policy. Near-zero lever or missing-branch fallback is native; branch changes can be abrupt, with no rate or robustness guarantee. It does not solve the earlier gap event or promote a default. The appended event/full plots shade intervention; up error uses each branch\'s own native target. Acceleration is a 50 ms root-velocity difference, not instantaneous force or whole-COM acceleration.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_2.png',dpi=120);plt.close(fig)
        fig=page('Evidence and limits',3)
        y=para(fig,.875,'Physical recordings and comparison',
            f"Recorded states: N {arms['N']['rows']}, S {arms['S']['rows']}; expected {defs['expected_rows']} for 133 s. "+completion+' Native N reproduces all 79 original I-91 fields, without a shortened terminal exception. The intervention changes gains at the current measured state; it does not use solved contact truth, read future terrain or replace the momentum observer.')
        y=para(fig,y,'Interrupted attempt and unchanged retry',
            'An initial S process ended with status 143 without closed arrays; its last console progress was near 131.995 s and the cause is unknown. It is retained as an interrupted attempt, not a completed trial. S alone was retried unchanged using the valid native comparator. Its partial console progress is not additional physical completion evidence.')
        y=para(fig,y,'Preserved source and bookkeeping corrections',
            'Feature stage01 is preserved before stage02 fixes accumulated-clock endpoints with exact 5 ms control indices 20360<=i<20840. Primary evaluator stage01 is preserved before stage02 corrects access to the nested feature ledger. These corrections preserve the physical gain policy and registered metric definitions. Final feature preflight has 11 focused contracts; runner has six selected contracts. These are scoped checks, not the full repository suite.')
        y=para(fig,y,'One gain intervention changes several command channels',
            'Restricting a shell-family calibration sub-bank changes all nonordinary-shaft gain rows and columns. This includes position, attitude, angular-rate and joint-rate terms, plus any belt-command rows present in that family gain. Native load weighting and the ordinary shaft row are retained. A reaction-sign diagnostic helps locate a concern; changing that entire family gain cannot isolate the effect of one coefficient or prove stability.')
        y=para(fig,y,'Keep the physical model and gap question separate',
            'Commands use exact simulated body state plus the observer and inferred geometry. Physical/mirror operating limits are [1.5,0.6,0.6] N m and [0.6,0.6] m/s; the original 0.3 m/s gain-design basis is retained. There is no new sensor or camera. The earlier I-95 gap-transfer trial shortened the stall but failed its prospective safety/recovery gates. This late-event gain probe leaves that independent issue open.')
        y=para(fig,y,'Evidence',
            'The closed primary report and event/full PNGs are the numeric sources of this reading copy. Raw/native, actually used and saved untouched-baseline references remain separate in those records. Source and input hashes are preserved beside this PDF. Results describe this route/start and intervention window; they do not establish performance for other phases or terrain.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_3.png',dpi=120);plt.close(fig)
        for path in [args.event_plot,args.full_plot]:
            fig=plt.figure(figsize=(11,12));ax=fig.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(path));ax.axis('off');pdf.savefig(fig);plt.close(fig)
        pdf.infodict()['Title']='I96: restricted shell-gain branch, time-gated causal findings'
    save(out/'artifact_manifest.json',dict(files={p.name:bind(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(out/'I96-gain-branch-findings.pdf')


if __name__=='__main__':main()
