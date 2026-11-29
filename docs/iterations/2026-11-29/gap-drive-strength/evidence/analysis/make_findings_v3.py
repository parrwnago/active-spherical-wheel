"""Posthoc I97/I98 reading copy; numerical reports and criteria stay unchanged."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
SIDE=ROOT/'results/straight_sideways_command_20261129/completed_stage01'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    f=plt.figure(figsize=(8.27,11.69),facecolor='white')
    f.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    f.text(.07,.912,'I-97 / I-98 | 29 November 2026 | Gazebo / DART | Native LQR and momentum observer',fontsize=8.3,color='#555')
    f.text(.07,.025,f'Gap test and saved-data sideways-command audit; original native baseline retained. | {n}',fontsize=7.8,color='#555')
    return f
def para(f,y,title,body):
    f.text(.07,y,title,fontsize=10.7,weight='bold',va='top');y-=.024
    lines=textwrap.wrap(body,99,break_long_words=False)
    f.text(.07,y,'\n'.join(lines),fontsize=9.3,linespacing=1.32,va='top')
    return y-.015*len(lines)-.023
def table(f,rect,rows):
    ax=f.add_axes(rect);ax.axis('off');t=ax.table(cellText=rows,colLabels=['Measure','Native N','Extra drive E'],colWidths=[.54,.23,.23],loc='center',cellLoc='left')
    t.auto_set_font_size(False);t.set_fontsize(8.4);t.scale(1,1.7)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def main():
    report=BASE/'evaluation/completed_stage01/report.json';plot=BASE/'evaluation/completed_stage01/gap_and_followup.png'
    out=HERE/'findings_stage03';out.mkdir(parents=True,exist_ok=False)
    inputs=[report,SIDE/'report.json',SIDE/'sideways_audit.png',BASE/'feature/settings.json',BASE/'verification/posthoc_strength_stage01/report.json']
    if plot.exists():inputs.append(plot)
    save(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):bind(Path(__file__))},
        inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Reading copy of closed primary reports only; no new gate or physical comparison.'))
    r=json.loads(report.read_text());side=json.loads((SIDE/'report.json').read_text())
    assert r['iteration']=='I-97' and side['iteration']=='I-98'
    snap=min(side['cases']['N']['snapshots'],key=lambda x:abs(x['time_s']-20.585));assert abs(snap['time_s']-20.585)<1e-8
    cross=snap['used_reference_root_cross_each_m_s']
    with PdfPages(out/'I97-I98-findings.pdf') as pdf:
        f=page('Balance feedback largely countered the boost',1)
        y=para(f,.875,'What this test changes',
            'Original eight, shaft +0.9 rad, yaw 158 degrees. During a persistent inferred two-rim stall, add torques toward the joint-rate references, bounded to [0.15,0.06,0.06] Nm. Use 0.5 s rise, at most 1 s hold and 0.5 s return. Native posture, gains, estimator hold, references and actuator caps stay unchanged. Synchronization/fade/clipping stay live. This 45 s prefix does not test goal arrival on the original 133 s route.')
        if 'native' in r:
            n,c=r['native'],r['candidate']
            def m(a,w,k,factor=1):return a['windows'][w][k]['maximum']*factor
            rows=[['25-40 s longest sampled stall',f"{n['longest_stall_s']:.3f} s",f"{c['longest_stall_s']:.3f} s"],
                ['25-40 s timed-error peak',f"{m(n,'local','timed_error_m',1000):.3f} mm",f"{m(c,'local','timed_error_m',1000):.3f} mm"],
                ['Whole 45 s path departure peak',f"{m(n,'whole','geometric_error_m',1000):.3f} mm",f"{m(c,'whole','geometric_error_m',1000):.3f} mm"],
                ['Whole 45 s absolute tilt peak',f"{m(n,'whole','absolute_tilt_deg'):.3f} deg",f"{m(c,'whole','absolute_tilt_deg'):.3f} deg"],
                ['Whole 45 s, 50 ms acceleration peak',f"{m(n,'whole','acceleration_50ms_3d_m_s2'):.3f} m/s2",f"{m(c,'whole','acceleration_50ms_3d_m_s2'):.3f} m/s2"],
                ['Whole 45 s total angular-speed peak',f"{m(n,'whole','total_angular_speed_rad_s'):.3f} rad/s",f"{m(c,'whole','total_angular_speed_rad_s'):.3f} rad/s"],
                ['Clipped-command exposure',f"{n['commands']['own']['clipped_any_seconds']:.3f} s",f"{c['commands']['own']['clipped_any_seconds']:.3f} s"],
                ['45 s timed-target error',f"{n['end']['timed_error_m']*1000:.3f} mm",f"{c['end']['timed_error_m']*1000:.3f} mm"]]
            table(f,[.07,.455,.86,.29],rows)
            failed=[x['name'] for x in r['checks'] if not x['passed']]
            y=para(f,.425,'Result and the registered comparison',
                'This conservative pulse does not provide enough benefit. Only the two benefit checks fail: stall duration and local timed-error peak. All nine other paired checks pass. The comparison retains the I95 gap benefit and paired safety criteria. A result in this one prefix is not full-route or all-configuration acceptance. The actual extra is recorded separately from native LQR/feedforward; its budget is not a guarantee of physical speed or acceleration.')
            y=para(f,y,'Why the delivered pulse had little effect',
                'At 29 s the helper adds +0.118 N m at the shaft, while the E branch native command differs from N by -0.125 N m. The net applied difference is only -0.0067 N m. The attitude-feedback term accounts for most of that opposing change; the same pattern appears at 30 s, with negligible extra translation. These dependent closed-loop terms show counteraction, not a force-cause percentage. The pulse was delivered without cap suppression. It rejects this fixed pulse, not all stronger-drive strategies, and does not size a new motor or test faster approach speed. Coordinating load transfer with the balance target remains a separate question.')
        else:
            y=para(f,y,'Incomplete physical comparison',r['decision']+'. The available recording does not establish a completed45s paired result. The interrupted or early-stopped case is retained without inventing missing metrics.')
        assert y>.045,y;pdf.savefig(f);f.savefig(out/'page_1.png',dpi=120);plt.close(f)
        f=page('Sideways action appears in the drive commands',2)
        y=para(f,.875,'The intended body motion and individual motor targets differ',
            f"In the straight -1.0rad case, the desired body cross-path speed is effectively zero. At 20.585 s, the shaft target contributes {cross[0]:+.6f}m/s and shellB {cross[2]:+.6f}m/s to compatible root cross motion at the inferred contact. They are meant to cancel. Requested rates are about +26.06/-91.90 rad/s; measured rates are only +2.11/-2.52 rad/s and the newly emitted torques hit+1.5/-0.6Nm. Cancellation of references does not guarantee cancellation of actual motion. These are no-slip kinematic contributions, not a conversion of torque into velocity.")
        y=para(f,y,'The early pulse is on the shell; later the belt is involved',
            'All admitted nonzero contact-force records during the complete 20.430-20.590 s reference-cluster holds are on shellB. During 20.590-21.000 s, belt B then has 134 nonzero-force records overlapping a nonzero held belt speed. Its compatible root cross component reaches about -0.590 m/s, toward the departure side. The recorded belt cross-force sum times 1 ms is -0.997 N s, while shellB contributes +0.735 N s. This is direct evidence of later outward belt action in the simulator, not evidence that the belt is innocent.')
        y=para(f,y,'Why this is not an actuator-cause percentage',
            'Belt force includes normal and tangential parts; normal force on a slope can have a lateral component independently of motor speed. Tangential force also responds to slip and body motion. Twenty-five zero-normal/nonzero-tangential belt rows are explicitly retained. These are sampled simulator force records, not exact solver impulses or validated hardware forces. The R case has a larger outward belt force integral but smaller departure, with a different opposing shell force. Whole histories matter.')
        y=para(f,y,'What we can say now',
            'A path-aligned body reference does not exclude sideways motor commands. Large opposing shaft/shell targets occur first; later belt commands and contact forces can act toward departure. The prior reference intervention establishes one contribution, while these logs do not isolate how much slope, each actuator, balance correction or slip caused the final error. A lateral balance command is not automatically a wrong contact assignment.')
        y=para(f,y,'Evidence scope',
            'I98 reuses the completed I95 native/reference-corrected pair: no new physical simulation. Native all 79 fields match I91; locator loads and rolling references reconstruct exactly, and LQR decomposition closes within 1.8e-15. Only kinematics/Jacobians are evaluated. I97 is a separate new matched gap-drive pair. Exact tested sources, raw/report hashes, failed setup stages and reproduction commands are retained with the iteration records.')
        assert y>.045,y;pdf.savefig(f);f.savefig(out/'page_2.png',dpi=120);plt.close(f)
        for p in [plot,SIDE/'sideways_audit.png']:
            if not p.exists():continue
            f=plt.figure(figsize=(11,15));ax=f.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(p));ax.axis('off');pdf.savefig(f);plt.close(f)
        pdf.infodict()['Title']='I97/I98: gap torque probe and sideways-command evidence'
    save(out/'artifact_manifest.json',dict(files={p.name:bind(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(out/'I97-I98-findings.pdf')
if __name__=='__main__':main()
