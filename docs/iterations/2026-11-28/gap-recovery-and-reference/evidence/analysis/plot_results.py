"""Recorded I95 feature-pair plots; no gate definitions or simulator calls."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def write(p,value):
    with p.open('x') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')


def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--feature',choices=['gap','reference'],required=True)
    ap.add_argument('--evaluation',type=Path,required=True)
    ap.add_argument('--native',type=Path,required=True)
    ap.add_argument('--candidate',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True);args=ap.parse_args()
    case='eight_p090_N' if args.feature=='gap' else 'straight_m100_N'
    inputs=[args.evaluation/'report.json',args.evaluation/'signals.npz']
    for p in [args.native,args.candidate]:inputs.extend([p/'child/campaign/runs'/case/'precision.npz',p/'feature_rows.jsonl'])
    out=args.output;out.mkdir(parents=True,exist_ok=False)
    write(out/'registered_before_arrays.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        scope='Display completed fixed metrics and all45s history; no new adoption gate or physics.',
        source={str(Path(__file__).resolve().relative_to(ROOT)):binding(Path(__file__))},
        inputs={str(p.resolve().relative_to(ROOT)):binding(p) for p in inputs},
        feature=args.feature,main_window_s=[0.,45.],local_window_s=[25.,40.] if args.feature=='gap' else [20.4,24.]))
    report=json.loads(inputs[0].read_text())
    if not (args.evaluation/'signals.npz').exists():raise ValueError('A physical early stop has no full comparison plot; preserve its report')
    signals=load(inputs[1]);raw={label:load(p/'child/campaign/runs'/case/'precision.npz') for label,p in [('native',args.native),('candidate',args.candidate)]}
    features={label:[json.loads(line) for line in (p/'feature_rows.jsonl').read_text().splitlines()] for label,p in [('native',args.native),('candidate',args.candidate)]}
    fig,axes=plt.subplots(6,1,figsize=(12,15),sharex=True)
    keys=['timed_error_m','geometric_error_m','xy_speed_m_s','raw_native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s']
    labels=['Timed error (mm)','Path distance (mm)','XY speed (mm/s)','Error to branch native up (deg)','Absolute tilt (deg)','Total angular speed (deg/s)']
    factors=[1000,1000,1000,1,1,180/np.pi]
    for label,color in [('native','#245a91'),('candidate','#d46d18')]:
        t=raw[label]['time_s']
        for ax,key,factor in zip(axes,keys,factors):
            sk=label+'__'+key
            if sk in signals:ax.plot(t,factor*signals[sk],label=label,color=color)
        if label=='candidate':
            axes[3].plot(t,signals[label+'__native_up_error_deg'],label='candidate: used target',ls=':',color='#25834d')
            axes[3].plot(t,signals[label+'__saved_native_up_error_deg'],label='candidate: saved baseline target',ls='--',color='#87569a',alpha=.7)
        if args.feature=='gap':
            active=np.array([row['feature'].get('mode')=='shift' for row in features[label]])
            axes[0].fill_between(t,0,1,where=active,transform=axes[0].get_xaxis_transform(),color=color,alpha=.07)
    for ax,ylabel in zip(axes,labels):
        ax.set_ylabel(ylabel);ax.grid(alpha=.25);ax.legend(fontsize=7);ax.set_xlim(0,45)
        for x in ([25,40] if args.feature=='gap' else [20.4,24,35]):ax.axvline(x,ls=':',color='gray',lw=.8)
    axes[-1].set_xlabel('Physical time (s); straight35–45 is goal hold; eight45 is still on original133s route')
    fig.suptitle('I-95 '+args.feature+' only | '+report['decision']+' | other feature not applied')
    fig.tight_layout(rect=(0,0,1,.97));fig.savefig(out/'whole45_comparison.png',dpi=145);fig.savefig(out/'whole45_comparison.pdf');plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for label,color in [('native','#245a91'),('candidate','#d46d18')]:
        p=raw[label];t=p['time_s'];normalized=np.max(abs(p['exact_requested'])/p['exact_input_bounds'],axis=1)
        axes[0].plot(t,normalized,label=label+' final request/bound',color=color)
        for j,name in enumerate(['shaft','shell A','shell B']):
            axes[2].plot(t,p['exact_feedback_reference_qvel'][:,6+j],label=label+' '+name,alpha=.8 if label=='candidate' else .45)
    t=raw['candidate']['time_s']
    if args.feature=='gap':
        values=np.array([row['feature']['delivered_offset_rad'] for row in features['candidate']]);axes[1].plot(t,np.degrees(np.linalg.norm(values,axis=1)),label='delivered gap offset (deg)')
        axes[1].set_ylabel('Posture offset (deg)')
    else:
        alpha=np.array([row['feature']['scale'] for row in features['candidate']]);fallback=np.array([not row['feature']['feasible_scalar_exists'] for row in features['candidate']]);axes[1].plot(t,alpha,label='joint-reference fraction');axes[1].scatter(t[fallback],alpha[fallback],s=7,color='red',label='no feasible scalar: native fallback');axes[1].set_ylabel('Reference fraction')
    axes[0].axhline(1,color='red',ls='--',lw=.8);axes[0].set_ylabel('Final request / limit');axes[2].set_ylabel('Used joint references (rad/s)')
    for ax in axes:ax.grid(alpha=.25);ax.legend(fontsize=7,ncol=2);ax.set_xlim(24,45) if args.feature=='gap' else ax.set_xlim(18,26)
    axes[-1].set_xlabel('Physical time (s); references are not motor velocity servos or measured motor limits')
    fig.suptitle('I-95 actual feature action and requested effort; clipping retained in data');fig.tight_layout(rect=(0,0,1,.96));fig.savefig(out/'feature_action.png',dpi=145);fig.savefig(out/'feature_action.pdf');plt.close(fig)
    write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(out)


if __name__=='__main__':main()
