"""Closed-report I100/I101/I102 straight-path reading copy, not new scoring."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;ZROOT=ROOT/'results/belt_transfer_response_20261129'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    fig=plt.figure(figsize=(8.27,11.69),facecolor='white');fig.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    fig.text(.07,.915,'I-100 / I-101 / I-102 | Gazebo / DART | Straight path, shaft -1.0 rad, yaw 113 deg',fontsize=8.3,color='#555')
    fig.text(.07,.025,f'Unsuccessful trials retained; selected native baseline retained, repository defaults unchanged. | {n}',fontsize=7.5,color='#555');return fig
def para(fig,y,title,body):
    fig.text(.07,y,title,fontsize=10.5,weight='bold',va='top');lines=textwrap.wrap(body,99,break_long_words=False)
    fig.text(.07,y-.024,'\n'.join(lines),fontsize=9.2,linespacing=1.3,va='top');return y-.044-.0146*len(lines)
def table(fig,rect,rows,labels):
    ax=fig.add_axes(rect);ax.axis('off');t=ax.table(cellText=rows,colLabels=labels,colWidths=[.49]+[.51/(len(labels)-1)]*(len(labels)-1),loc='center',cellLoc='left');t.auto_set_font_size(False);t.set_fontsize(8.3);t.scale(1,1.65)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def f(x,scale=1,unit=''):return f'{x*scale:.3f} {unit}'.strip()
def main():
    out=HERE/'findings_stage01';out.mkdir(exist_ok=False)
    paths=dict(zreport=ZROOT/'evaluation/completed_stage01/report.json',zagreement=ZROOT/'verification/comparison_stage01/report.json',scope=ROOT/'results/reference_state_scope_20261129/completed_stage01/report.json',report=BASE/'evaluation/completed_stage01/report.json',agreement=BASE/'verification/comparison_stage01/report.json',metadata=BASE/'evaluation/fallback_metadata_stage01/report.json',zplot=ZROOT/'evaluation/completed_stage01/event.png',mplot=BASE/'evaluation/completed_stage01/full.png')
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in paths.values()},scope='Posthoc reading copy of closed primary/independent and explicit metadata reports; no new physics or metric definitions.'))
    zs=json.loads(paths['zreport'].read_text());r=json.loads(paths['report'].read_text());scope=json.loads(paths['scope'].read_text());meta=json.loads(paths['metadata'].read_text());za=json.loads(paths['zagreement'].read_text());ma=json.loads(paths['agreement'].read_text());assert zs['iteration']=='I-100' and r['iteration']=='I-102'
    zrows=[]
    for label,window,key,scale,unit in [('20-24 s path departure peak','event','geometric_error_m',1000,'mm'),('20-24 s 50 ms acceleration peak','event','acceleration_50ms_3d_m_s2',1,'m/s2'),('Final 2 s total rotation maximum','final','total_angular_speed_rad_s',180/np.pi,'deg/s')]:zrows.append([label]+[f(zs['arms'][a]['windows'][window][key]['maximum'],scale,unit) for a in ['N','Z']])
    mrows=[]
    for label,window,key,scale,unit in [('20.4-24 s path departure peak','local','geometric_error_m',1000,'mm'),('0-45 s 50 ms acceleration peak','whole','acceleration_50ms_3d_m_s2',1,'m/s2'),('0-45 s total angular-speed peak','whole','total_angular_speed_rad_s',180/np.pi,'deg/s'),('Final 2 s XY-speed maximum','tail','xy_speed_m_s',1000,'mm/s'),('Final 2 s total-rotation maximum','tail','total_angular_speed_rad_s',180/np.pi,'deg/s')]:mrows.append([label]+[f(r['arms'][a]['windows'][window][key]['maximum'],scale,unit) for a in ['N','R','M']])
    with PdfPages(out/'I100-I102-straight-diagnostic-findings.pdf') as pdf:
        fig=page('The belt contributes; it is not the whole cause',1)
        y=para(fig,.875,'I-100 removes one downstream feedback branch','A short clock-gated probe removes only belt B LQR output during [20.590,21.000) s, leaving the earlier shaft/shell reference burst intact. The native raw -K e ledger is preserved and a separate opposite delta is added before synchronization. References, gains, joint torques, inferred contact, observer, rolling/support feedforward, preparation and caps stay native. The intervention has 48 nonzero rows and first changes applied input at 20.605 s, physical state at 20.610 s.')
        table(fig,[.07,.515,.86,.18],zrows,['Measure','Native N','Belt probe Z'])
        y=para(fig,.47,'A modest effect does not demonstrate a complete fix','Path departure falls from '+zrows[0][1]+' to '+zrows[0][2]+'. This establishes a contribution of that feedback branch in the tested history; it does not assign a percentage to belt force or establish a wrong contact as the initiating cause. Z still fails the required final total-rotation hold (0.05 rad/s, or 2.865 deg/s). The clock mask is a causal diagnostic, not a contact-triggered deployed policy.')
        y=para(fig,y,'I-101 checks a tempting internal-state explanation','R changes joint-rate references before native feedback and thus changes cached/nominal references. A source plus saved-log audit found '+str(scope['modified_reference_rows'])+' modified rows, no contact dropouts, and no faded rows. In rolling-shaft mode the material shaft-angle target is overwritten and shell-angle errors are zero; synchronization uses measured state. Those altered nominal states therefore do not feed the tested commands. A torque-only rewrite would be algebraically equivalent here, apart from numerical ordering; it was not presented as a new physical improvement.')
        y=para(fig,y,'Evidence limits','All I-100 runs finish the full original 45 s route and ten-second goal hold. N reproduces all 79 original fields; independent agreement covers 471 comparisons. I-101 is a read-only mechanism audit and adds no physical run. Both remain visible even though neither supplies the requested general fix.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_1.png',dpi=120);plt.close(fig)
        fig=page('A better instantaneous fallback tracks worse',2)
        y=para(fig,.875,'I-102 changes only R\'s infeasible-reference fallback','R scales travel-induced joint-rate references using current LQR gain and total command headroom while retaining native posture, position and measured-rate damping. When no scalar scale is feasible, M minimizes the largest command divided by its actual bound over scales from zero to one. Its feasible branch is exactly R. The static optimum is a command-space diagnostic; it is not an optimized robot trajectory.')
        table(fig,[.07,.48,.86,.25],mrows,['Measure','Native N','Original R','Fallback M'])
        y=para(fig,.435,'Why M is rejected','M reduces whole-run acceleration relative to R but loses most of R\'s path improvement: '+mrows[0][2]+' becomes '+mrows[0][3]+'. It fails the unchanged half-native local departure requirement (75.507 mm) and paired final angular-speed allowance (18.965 deg/s). Original full-route failures remain separately reported. Better same-state command violation is not evidence of better closed-loop recovery.')
        y=para(fig,y,'What the six fallback rows actually do','All six M fallback scales are zero, at 20.435, 20.440, 20.580, 20.585, 20.590 and 20.595 s. Their same-state normalized peaks improve but remain above one, so none is a hard-feasibility certificate; actual final clipping remains. The primary scales=[1,1] field describes the first/last whole-trajectory rows only. The explicitly labelled later metadata supplement supplies the fallback-only range [0,0].')
        y=para(fig,y,'Integrity and decision','Fresh N/R/M full 45 s recordings finish without physical failure; N matches all 79 I-91 fields and R all 79 historical I-95 R fields. Independent reduction agrees on 864 comparisons (maximum discrepancy 8.88e-16), including six independent linear-program objectives. Keep the selected native baseline. These studies narrow the mechanism but do not solve the straight-path departure or satisfy the requested settled stop.')
        assert y>.045,y;pdf.savefig(fig);fig.savefig(out/'page_2.png',dpi=120);plt.close(fig)
        for key in ['zplot','mplot']:
            fig=plt.figure(figsize=(11,12));ax=fig.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(paths[key]));ax.axis('off');pdf.savefig(fig);plt.close(fig)
        pdf.infodict()['Title']='I100-I102: straight-path diagnostic progress and rejected candidates'
    save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(out/'I100-I102-straight-diagnostic-findings.pdf')
if __name__=='__main__':main()
