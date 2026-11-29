"""I95 reading copy of closed results; no new gates or physics."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib, json, textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')
def page(title,n):
    f=plt.figure(figsize=(8.27,11.69),facecolor='white')
    f.text(.07,.955,title,fontsize=17,weight='bold',va='top',color='#153b52')
    f.text(.07,.91,'I-95 | 28 November 2026 | Gazebo / DART | Two independent paired experiments',fontsize=8.5,color='#555')
    f.text(.07,.025,f'Both candidates rejected under fixed continuation gates; baseline unchanged. | {n}',fontsize=8,color='#555')
    return f
def para(f,y,title,body):
    f.text(.07,y,title,fontsize=11,weight='bold',va='top');y-=.025
    lines=textwrap.wrap(body,99,break_long_words=False)
    f.text(.07,y,'\n'.join(lines),fontsize=9.5,linespacing=1.35,va='top')
    return y-len(lines)*.0155-.025
def table(f,rect,rows):
    ax=f.add_axes(rect);ax.axis('off');t=ax.table(cellText=rows,colLabels=['Measure','Native','Candidate'],colWidths=[.54,.23,.23],loc='center',cellLoc='left')
    t.auto_set_font_size(False);t.set_fontsize(8.5);t.scale(1,1.7)
    for (r,c),cell in t.get_celld().items():
        cell.set_edgecolor('#d0d8dd')
        if r==0:cell.set_facecolor('#153b52');cell.set_text_props(color='white',weight='bold')
def main():
    out=HERE/'findings_stage01';out.mkdir(exist_ok=False)
    inputs=[BASE/'evaluation/completed_reference_stage01/report.json',BASE/'evaluation/completed_gap_stage01/report.json',
        ROOT/'docs/iterations/2026-11-28/gap-recovery-and-reference/COMPLETED.md',
        HERE/'reference_stage01/whole45_comparison.png',HERE/'gap_stage01/whole45_comparison.png']
    write(out/'registered_before_reports.json',dict(utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},
        inputs={str(p.relative_to(ROOT)):binding(p) for p in inputs},scope='Posthoc reading copy of closed results; not new acceptance criteria.'))
    for p in inputs[:2]:assert json.loads(p.read_text())['decision']=='STOP_FEATURE_INITIAL_REGRESSION'
    with PdfPages(out/'I95-gap-and-deviation-findings.pdf') as pdf:
        f=page('Better local motion, insufficient overall recovery',1)
        y=para(f,.875,'R: constrain travel reference using the current LQR gain',
            'Straight path, shaft -1.0 rad, original yaw113 degrees, full45s including goal hold. Scale only travel-induced joint-rate references using total pre-sync input headroom. Preserve balance, position and measured-rate damping. Keep feedforward, native observer, gains, preview and final clipping. This is not constrained LQR; no feasible scalar means an explicit native fallback.')
        table(f,[.07,.49,.86,.26],[['20.4-24s path departure peak','151.014 mm','68.622 mm'],['Whole45s path RMS','33.850 mm','15.102 mm'],['Whole45s absolute tilt peak','8.389 deg','8.389 deg'],['Whole45s 50ms acceleration peak','4.613 m/s2','6.740 m/s2'],['Final2s maximum goal distance','10.619 mm','1.511 mm'],['Final2s maximum XY speed','46.562 mm/s','0.108 mm/s'],['Final2s maximum total rotation','16.965 deg/s','4.701 deg/s']])
        y=para(f,.46,'Why R is rejected despite better arrival',
            'The larger acceleration at32.120s exceeds the fixed5.074m/s2 paired limit. The reference scale is already1 throughout31.8-32.4s and last changes at20.815s. This later peak follows a different motion/contact history, with shell/belt chatter and gain changes; it is not a direct scale-recovery pulse. The50ms metric uses velocity samples32.070-32.120s. Both reference cases also fail the original2.865deg/s rotation-stop requirement.')
        y=para(f,y,'What was verified',
            'Four completed physical runs,9001states each. Fresh native histories reproduce all79 I91fields, with the declared terminal-held exception for the shortened eight. First R command/state differences20.430/20.435s. Independent reduction agrees on296scalars and17decisions; maximum discrepancy8.88e-16. This is verification of the same pair, not extra trials.')
        y=para(f,y,'Scope and model limits',
            'Original native LQR plus momentum observer and120ms geometric preview. Exact simulated body state, inferred contact information; solver contact data is evaluation-only. Original gain design, .60m/s experimental belt operating cap and [1.5,.6,.6]Nm torque bounds. No camera, new sensor or live dynamic forecast. No full-repository test-suite claim.')
        assert y>.045;pdf.savefig(f);f.savefig(out/'page_1.png',dpi=110);plt.close(f)
        f=page('A deliberate gap exit needs controlled recovery',2)
        y=para(f,.875,'G: bounded posture transfer, retaining the estimator hold',
            'Eight path, shaft+.9rad, yaw158degrees. Run45s of the original133s route. Detect persistent requested travel with near-zero motion and inferred two-rim support; add a latched lean offset up to2.5degrees at requested .8deg/s with smooth return. Keep the native normal hold and filter. An offset bound does not bound the entire moving native target or physical acceleration.')
        table(f,[.07,.49,.86,.26],[['25-40s longest sampled stall','10.285 s','2.815 s'],['25-40s timed error peak','227.313 mm','83.436 mm'],['Whole45s path departure peak','95.380 mm','42.162 mm'],['Whole45s absolute tilt peak','8.377 deg','11.391 deg'],['Whole45s 50ms acceleration peak','2.214 m/s2','5.655 m/s2'],['Whole45s total rotation peak','.581 rad/s','1.093 rad/s'],['Clipped-command exposure','0 s','.310 s'],['45s timed target error','6.759 mm','37.857 mm']])
        y=para(f,.46,'Why G is rejected',
            'Both benefit gates pass, but tilt, acceleration, angular speed, clipping and45s timed error regress beyond their fixed limits. The new command first differs at28.345s; physical state at28.350s. This45s prefix does not test arrival or final rotation settling. Independent reduction agrees on266scalars and11decisions, maximum discrepancy8.88e-16.')
        y=para(f,y,'Later peaks are not caused by an active extra offset at that instant',
            'Return starts31.190s and the maneuver becomes idle36.520s. At38.285s maximum tilt, added offset is only.000407degrees; the native target itself is11.052degrees. In41-42s the extra offset is negligible while native target rate reaches172.867deg/s. Actual and inferred contact families agree at the later peaks. Earlier transfer still changed the history; chronology alone does not identify a force cause.')
        y=para(f,y,'A separate late-eight gain hypothesis',
            'The travel-reference correction cannot prevent the original102.760s departure: its first saved-state action is103.615s. Native shell-gain interpolation crosses calibration intervals where flat-ground support would be a belt. On uneven terrain a shell may still carry load, and gains from opposite shaft-lever branches can cancel. I96 tests a time-gated restriction to existing samples on the current shaft-lever branch. This is a causal probe, not a proven stability fix or an I95 threshold adjustment.')
        assert y>.045;pdf.savefig(f);f.savefig(out/'page_2.png',dpi=110);plt.close(f)
        for p in inputs[3:]:
            f=plt.figure(figsize=(10,13));ax=f.add_axes([.01,.01,.98,.98]);ax.imshow(plt.imread(p));ax.axis('off');pdf.savefig(f);plt.close(f)
        pdf.infodict()['Title']='I95: gap transfer and reference effort, retained benefits and regressions'
    write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(out/'I95-gap-and-deviation-findings.pdf')
if __name__=='__main__':main()
