"""Human-facing summary of the closed I90 model screen; no new predictions."""
from pathlib import Path
import json,textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
BASE=Path(__file__).resolve().parents[1]

def main():
    out=BASE/'curation/summary_stage01';out.mkdir(exist_ok=False)
    source=BASE/'evaluation/completed_stage01';r=json.loads((source/'report.json').read_text());v=r['primary']['velocity'];w=r['primary']['world_angular_velocity'];up=r['primary']['up_direction_error_deg']
    fig=plt.figure(figsize=(8.27,11.69));ax=fig.add_axes([.08,.06,.84,.88]);ax.axis('off')
    ax.text(0,1,'I-90: check the model before redesigning LQR',fontsize=16,weight='bold',va='top')
    y=.925
    paragraphs=[
        'Result: the existing local-plane predictor fails the predeclared dynamic-accuracy screen. The conditional LQR redesign stops here. No candidate gains, new Gazebo trajectory or production/default change were made.',
        'Why check this? The controller changes its lean target and holding torque with inferred contact, but its gain library is designed on flat ground. We wanted to test whether a slope-aware gain design was justified. Model accuracy is a necessary first check; this result does not prove the current gains cause the deviation.',
        'Method: 46 separate five-millisecond predictions at the recorded native states from 105.520 to 105.745 s. Current simulated q/v and inferred contact point, normal, load and friction build a private plane. Calibration uses the previous applied input; each forecast uses the current held input. Future terrain/contact truth does not enter prediction.',
        'The model receives the measured state again for every interval. Therefore a tiny position or tilt error can hide a large error in the change of velocity. The primary screen measures those changes and compares with keeping velocity constant.'
    ]
    for text in paragraphs:
        lines=textwrap.wrap(text,94);ax.text(0,y,'\n'.join(lines),fontsize=9.5,va='top',linespacing=1.3);y-=.019*len(lines)+.022
    rows=[['All 46 intervals retained','Model error','Allowed','Result'],
        ['Linear velocity change RMS (mm/s)',f"{1000*v['error']['rms']:.3f}",f"{1000*v['rms_error_limit']:.3f}",'FAIL'],
        ['Linear velocity change max (mm/s)',f"{1000*v['error']['maximum']:.3f}",f"{1000*v['max_error_limit']:.3f}",'FAIL'],
        ['World angular change RMS (rad/s)',f"{w['error']['rms']:.6f}",f"{w['rms_error_limit']:.6f}",'FAIL'],
        ['World angular change max (rad/s)',f"{w['error']['maximum']:.6f}",f"{w['max_error_limit']:.6f}",'FAIL'],
        ['Up-direction error RMS (degrees)',f"{up['rms']:.6f}",'0.010','PASS']]
    table=ax.table(cellText=rows,cellLoc='left',colWidths=[.53,.18,.18,.11],bbox=[0,y-.22,1,.215]);table.auto_set_font_size(False);table.set_fontsize(8.7)
    for j in range(4):table[(0,j)].set_facecolor('#dfeaf5');table[(0,j)].set_text_props(weight='bold')
    y-=.26
    paragraphs=[
        'Partial utility: the model reduces RMS error versus constant velocity by 42.9% for translation and 61.8% for world rotation. However, its remaining RMS errors are 57.1% and 38.2% of the actual changes; the selected relative-accuracy criterion is 20%. All eight integrity checks pass; four accuracy checks fail (14/18 total pass).',
        'Where it struggles: the largest errors occur in 105.520-105.525 s, which includes a recorded contact-free solve. Errors also exceed the selected RMS criteria in the following 20 loaded intervals. This is not only one dropout outlier. One later plane-load fit misses by 6.023 N; that fit occurs AFTER the worst prediction, so it does not explain that earlier peak.',
        'Independent checks: all 20 compared scalars and 10 adequacy decisions agree. The implemented native feedback error and velocity reference reconstruct exactly; the LQR command differs by at most 2.22e-16. This verifies bookkeeping, not correct gain choice or live-loop stability.',
        'Decision: keep the native LQR, momentum observer and feedforward. Preserve this model limitation before selecting a gain redesign. No claim that the observer is wrong or that LQR recovery cannot be improved follows from this one-step screen.'
    ]
    for text in paragraphs:
        lines=textwrap.wrap(text,99);ax.text(0,y,'\n'.join(lines),fontsize=8.8,va='top',linespacing=1.3);y-=.0167*len(lines)+.019
    ax.text(0,-.015,'28 November 2026 | docs/iterations/2026-11-28/local-balance-response/',fontsize=8,color='#555555')
    fig.savefig(out/'findings_preview.png',dpi=150)
    with PdfPages(out/'I90-local-balance-model-findings.pdf') as pdf:
        pdf.savefig(fig);plt.close(fig)
        f=plt.figure(figsize=(8.27,11.69));a=f.add_axes([.02,.02,.96,.96]);a.imshow(plt.imread(source/'local_prediction.png'));a.axis('off');pdf.savefig(f);plt.close(f)
    print(out/'I90-local-balance-model-findings.pdf')

if __name__=='__main__':main()
