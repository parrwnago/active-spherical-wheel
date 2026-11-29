"""Static figures from the already registered saved-state lookup audit."""
from pathlib import Path
from datetime import datetime,timezone
import json,hashlib,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def main():
    out=HERE/'figures_stage01';out.mkdir(exist_ok=False)
    source=HERE/'completed_stage01/compact.csv'
    (out/'registered_before_plot.json').write_text(json.dumps(dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),input=bind(source),scope='Plot the registered same-state algebra audit; no policy or metrics changed'),indent=2)+'\n')
    with source.open() as f:rows=list(csv.DictReader(f))
    fig,axes=plt.subplots(2,2,figsize=(11,6),sharex='col',layout='constrained')
    for column,(case,label,at) in enumerate([('eight_p030_N','Eight +0.3 rad',102.575),('eight_p090_N','Eight +0.9 rad',102.115)]):
        selected=[r for r in rows if r['case']==case];t=np.array([float(r['time_s']) for r in selected]);ax=axes[0,column]
        for key,name,color in [('native_roll','Native','C0'),('restricted_roll','Branch-restricted shadow','C1'),('shaft_only_roll','Shaft-coordinate shadow','C2')]:
            ax.plot(t,[float(r[key]) for r in selected],label=name,color=color,lw=1.7)
        ax.axhline(0,color='.3',lw=.8);ax.axvline(at,color='.4',ls=':',label='Known shell return')
        ax.set_title(label);ax.set_ylabel('Direct shell reaction / roll error\n(N m/rad); both shell rows')
        bottom=axes[1,column]
        bottom.plot(t,[float(r['shaft_cos']) for r in selected],label='cos(actual shaft)',lw=1.7)
        bottom.plot(t,np.cos([float(r['phase']) for r in selected]),label='cos(native vertical phase)',lw=1.7)
        bottom.axhline(0,color='.3',lw=.8);bottom.axvline(at,color='.4',ls=':');bottom.set_ylabel('Lever / scheduling sign');bottom.set_xlabel('Physical time (s)')
        for a in [ax,bottom]:a.grid(alpha=.2);a.set_xlim(102,103.3)
    axes[0,0].legend(fontsize=8,loc='lower left');axes[1,0].legend(fontsize=8)
    fig.suptitle('Saved native states: gain scheduling hypothesis, not predicted motion',fontsize=13)
    fig.savefig(out/'late_eight_gain_shadow.png',dpi=180);fig.savefig(out/'late_eight_gain_shadow.pdf');plt.close(fig)
    selected=[r for r in rows if r['case']=='straight_m100_R'];t=np.array([float(r['time_s']) for r in selected]);fig,axes=plt.subplots(3,1,figsize=(10,6),sharex=True,layout='constrained')
    axes[0].plot(t,[float(r['alpha']) for r in selected],label='R reference scale');axes[0].set_ylim(.95,1.05);axes[0].set_ylabel('Scale');axes[0].legend()
    axes[1].plot(t,[float(r['gain_step']) for r in selected]);axes[1].set_ylabel('Gain step\nFrobenius norm')
    modes={'shell_A':0,'shell_B':1,'belt_A':2,'belt_B':3}
    axes[2].step(t,[modes[r['inferred_dominant']] for r in selected],where='post',label='Inferred dominant support')
    axes[2].scatter(t,[modes[r['truth_dominant']] for r in selected],s=8,marker='x',label='Simulated actual dominant support',color='C1')
    axes[2].set_yticks(list(modes.values()),list(modes));axes[2].set_ylabel('Support');axes[2].set_xlabel('Physical time (s)');axes[2].legend(fontsize=8)
    for a in axes:a.axvspan(32.07,32.12,color='C3',alpha=.12);a.grid(alpha=.2);a.set_xlim(31.8,32.4)
    fig.suptitle('R acceleration window: reference projection inactive; handoffs continue\nShaded: 50 ms velocity-difference interval ending at 32.120 s',fontsize=12)
    fig.savefig(out/'R_posthoc_acceleration.png',dpi=180);fig.savefig(out/'R_posthoc_acceleration.pdf');plt.close(fig)
    (out/'artifact_manifest.json').write_text(json.dumps({p.name:bind(p) for p in out.iterdir() if p.is_file()},indent=2)+'\n')


if __name__=='__main__':main()
