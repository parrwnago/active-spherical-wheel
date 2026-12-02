#!/usr/bin/env python3
"""I-118: compact publication view of unchanged I-117 tilt recovery samples."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

ROOT=next(p for p in Path(__file__).resolve().parents if (p/'config/model.yaml').is_file())
DEFAULT_INPUT=ROOT/'docs/iterations/2026-12-01/recovery-region/analysis/final_stage06/report.json'
SUPPORTS=('shell_A','shell_B','belt_A','belt_B')
COLORS={'settled':'#17865b','upright_unsettled':'#dc982d','invalid_incomplete':'#24313f'}
LABELS={'settled':'Recovered','upright_unsettled':'Not settled by 10 s','invalid_incomplete':'Setup failure'}
NAVY='#193852'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def bind(path):
    path=Path(path).resolve()
    return {'path':str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path),
            'bytes':path.stat().st_size,'sha256':sha(path)}


def dump(path,value):Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,default=DEFAULT_INPUT)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(__file__,out/'executed_build_empirical_diagram.py')
    registration={'iteration':'I-118','source':bind(__file__),'input':bind(args.input),
                  'new_physics_episodes':0,'selection':'All I117 declared tilt starts: requested body roll rate zero; no outcome-based point exclusion.',
                  'meaning':'Sampled 10-second body/position recovery, not certified nonlinear ROA.'}
    dump(out/'registered_before_render.json',registration)
    original=json.loads(args.input.read_text())
    assert original['criteria']=={'tilt_deg':.5,'goal_distance_m':.02,'xy_speed_m_s':.02,'angular_speed_rad_s':.05}
    assert original['final_window_s']==[8.,10.]
    assert original['conditions']['gravity_m_s2']==[0.,0.,-9.81]
    assert original['conditions']['operating_bounds']==[1.5,.6,.6,.6,.6]
    rows=[r for r in original['cases'] if r['case']['roll_rate_deg_s']==0]
    assert len(rows)==324 and len({r['case']['case_id'] for r in rows})==324
    assert all(r['selected_campaign']=='original' for r in rows)
    assert set(r['outcome'] for r in rows)==set(COLORS)
    expected_grid={(x,y) for x in range(-8,9,2) for y in range(-8,9,2)}
    per_support={}
    points=[]
    for support in SUPPORTS:
        group=[r for r in rows if r['case']['support']==support]
        assert {(r['case']['roll_deg'],r['case']['pitch_deg']) for r in group}==expected_grid
        counts=Counter(r['outcome'] for r in group)
        valid=counts['settled']+counts['upright_unsettled']
        per_support[support]={'planned':len(group),'valid':valid,'counts':dict(counts),
                              'nominal_phase_rad':group[0]['case']['nominal_phase_rad']}
        for row in group:
            c=row['case'];assert not any(c['initial_qvel'])
            points.append({'case_id':c['case_id'],'support':support,'roll_deg':c['roll_deg'],
                           'pitch_deg':c['pitch_deg'],'outcome':row['outcome'],
                           'nominal_phase_rad':c['nominal_phase_rad']})
    counts=Counter(r['outcome'] for r in rows)
    assert counts=={'settled':299,'upright_unsettled':22,'invalid_incomplete':3}
    with (out/'plotted_points.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(points[0]));writer.writeheader();writer.writerows(points)
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9.5,'text.color':NAVY,
                         'axes.labelcolor':NAVY,'xtick.color':NAVY,'ytick.color':NAVY,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'svg.fonttype':'none','pdf.fonttype':42})
    fig,axes=plt.subplots(2,2,figsize=(6.8,6.5))
    fig.subplots_adjust(left=.115,right=.97,bottom=.30,top=.815,wspace=.32,hspace=.85)
    for ax,support in zip(axes.flat,SUPPORTS):
        panel=[p for p in points if p['support']==support]
        info=per_support[support]
        for outcome,color in COLORS.items():
            selected=[p for p in panel if p['outcome']==outcome]
            ax.scatter([p['roll_deg'] for p in selected],[p['pitch_deg'] for p in selected],
                       s=29 if outcome!='invalid_incomplete' else 64,
                       marker='o' if outcome!='invalid_incomplete' else 'x',
                       c=color,linewidths=1.5,zorder=3)
        ax.set(xlim=(-9,9),ylim=(-9,9),xlabel='Initial roll (deg)',ylabel='Initial pitch (deg)')
        ax.set_xticks([-8,-4,0,4,8]);ax.set_yticks([-8,-4,0,4,8])
        ax.set_xticks(np.arange(-8,9,2),minor=True);ax.set_yticks(np.arange(-8,9,2),minor=True)
        ax.grid(which='both',color='#e9edef',linewidth=.6,zorder=0)
        title=f"{support.replace('_',' ').title()}  ({info['nominal_phase_rad']:+.2f} rad)"
        subtitle=f"{info['counts'].get('settled',0)}/{info['valid']} recovered"
        if info['counts'].get('invalid_incomplete'):subtitle+=f"; {info['counts']['invalid_incomplete']} setup gap"
        ax.set_title(title+'\n'+subtitle,fontsize=10,pad=7)
    fig.text(.5,.965,'Measured recovery region',ha='center',fontsize=17,fontweight='bold')
    fig.text(.5,.923,'299 recovered  ·  22 upright but unsettled  ·  3 setup gaps',ha='center',fontsize=10)
    handles=[Line2D([],[],marker='o' if k!='invalid_incomplete' else 'x',color=c,
                    linestyle='',markersize=6,label=LABELS[k]) for k,c in COLORS.items()]
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.172),ncol=3,
               frameon=False,fontsize=9,handletextpad=.35,columnspacing=1.1)
    fig.text(.5,.141,'Requested start: zero velocities; roll/pitch offsets about each nominal pose.',ha='center',fontsize=8.8)
    fig.text(.5,.111,'Recover: final 2 s tilt <0.5°, goal <20 mm, speed <20 mm/s, body rotation <0.05 rad/s.',ha='center',fontsize=8.2)
    fig.text(.5,.080,'Native N · Gazebo/DART · flat ground · g = 9.81 m/s² · operating belts ≤0.6 m/s',ha='center',fontsize=8.6)
    fig.text(.5,.036,'Each dot is a tested start. No boundary between samples is certified.',ha='center',fontsize=9.2,fontweight='bold')
    for ext in ('pdf','svg','png'):fig.savefig(out/f'empirical_recovery_region.{ext}',dpi=260)
    plt.close(fig)
    report={'iteration':'I-118','status':'rendered from unchanged I117 data','new_physics_episodes':0,
            'input':registration['input'],'selection':registration['selection'],
            'plotted_unique_starts':len(points),'valid_histories':321,'counts':dict(counts),
            'per_support':per_support,'criteria':original['criteria'],'final_window_s':[8.,10.],
            'conditions':original['conditions'],'point_table':bind(out/'plotted_points.csv'),
            'qualifications':['Orange means not settled within the declared 10 s test, not proven outside an asymptotic ROA.',
                              'Startup failures are unknown recovery outcomes; they are excluded from valid-start denominators.',
                              'Other valid support slices have no observed non-settling boundary inside this grid; 8 degrees is not a recovery limit.',
                              'Body/task settling does not require all internal joint velocities or free heading/material angles to return to zero.',
                              'Requested velocities are zero; recorded release states include the unchanged native 1 us reset step.',
                              'Four representative support phases, ideal measured state, level plane and assumed physical model; no hardware or Mars-gravity claim.']}
    dump(out/'report.json',report)
    dump(out/'artifact_manifest.json',{'iteration':'I-118','files':[bind(p) for p in sorted(out.iterdir()) if p.is_file()]})
    print(json.dumps({'status':'complete','output':str(out),'plotted_points':len(points),'counts':dict(counts),'new_physics_episodes':0}))


if __name__=='__main__':main()
