#!/usr/bin/env python3
"""I-119: synthesize preserved recovery/estimator/preview results for the poster."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np


ROOT=Path(__file__).resolve().parents[1]
DAY=ROOT/'docs/iterations/2026-12-01'
NAVY='#18385e'; BLUE='#326c9e'; GREEN='#16856d'; ORANGE='#e4a132'; GREY='#728397'; INK='#283346'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def bind(path):
    path=Path(path).resolve()
    return dict(path=str(path.relative_to(ROOT)),bytes=path.stat().st_size,sha256=digest(path))


def dump(path,value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args(); out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    source=out/'executed_build-poster-results-synthesis.py';shutil.copyfile(__file__,source)
    paths=dict(recovery=DAY/'recovery-region/analysis/final_stage06/report.json',
        selection=DAY/'recovery-region/analysis/final_stage06/representative_selection.json',
        contact=DAY/'poster-control-analysis/contact/revision04/report.json',
        theory=DAY/'poster-control-analysis/controller/report.json',
        settling=DAY/'poster-results-synthesis/supplemental_metrics/stage01/report.json')
    recovery,selection,contact,theory,settling=[json.loads(paths[k].read_text()) for k in paths]
    assert recovery['views']['tilt']['outcomes']==dict(upright_unsettled=22,settled=299,invalid_incomplete=3)
    assert recovery['conditions']['gravity_m_s2']==[0.,0.,-9.81]
    assert selection['posthoc'] and selection['outcomes']==['settled','upright_unsettled']
    selected_ids=['shell_A_rm004_pm002_wp000','shell_A_rm002_pm004_wp000']
    assert [r['case_id'] for r in selection['cases']]==selected_ids
    source_rows={r['case']['case_id']:r for r in recovery['cases']}
    bindings={r['path']:r for r in recovery['input_bindings']}
    raw_paths=[]
    for cid in selected_ids:
        p=Path(source_rows[cid]['source_summary']).with_name('rollout.npz')
        row=bindings[str(p.relative_to(ROOT))]
        assert p.stat().st_size==row['bytes'] and digest(p)==row['sha256']
        raw_paths.append(p)
    dump(out/'registered_before_rendering.json',dict(iteration='I-119',source=bind(source),
        inputs=[bind(p) for p in paths.values()],bound_raw_examples=[bind(p) for p in raw_paths],
        new_physics_episodes=0,scope='Figure synthesis from prior descriptive results; no controller or estimator change.'))
    curves=[]
    for cid,p in zip(selected_ids,raw_paths):
        with np.load(p,allow_pickle=False) as raw:
            t=raw['time_s'].copy();q=raw['qpos'].copy()
        tilt=np.rad2deg(np.arccos(np.clip(1-2*(q[:,4]**2+q[:,5]**2),-1,1)))
        goal=np.linalg.norm(q[:,:2],axis=1)*1000
        assert len(t)==2001 and abs(t[-1]-10)<1e-8
        window=t>=8-1e-9
        assert abs(tilt[window].max()-source_rows[cid]['final_window_metrics']['tilt_deg'])<3e-5
        assert abs(goal[window].max()/1000-source_rows[cid]['final_window_metrics']['goal_distance_m'])<1e-10
        curves.append(dict(case_id=cid,time_s=t,tilt_deg=tilt,goal_mm=goal))
    est=contact['estimator']['0.05'];scores=contact['preview']['thresholds']['0.05']
    names=['current_geometric_exposure_persistence','future_geometric_exposure','current_inferred_load_persistence']
    chosen=[scores[n]['currently_truth_unloaded'] for n in names]
    assert all(s['n']==15669 and s['tp']+s['fn']==282 for s in chosen)
    tilt_timing=settling['timing']['tilt']
    assert tilt_timing['successful_histories']==299 and tilt_timing['valid_histories']==321
    median,p95=tilt_timing['seconds']['median'],tilt_timing['seconds']['p95']
    assert abs(median-2.15)<1e-9 and abs(p95-3.23)<1e-9
    shell_a=[r for r in recovery['cases'] if r['case']['support']=='shell_A' and 'tilt' in r['case']['views']]
    assert len(shell_a)==81
    assert Counter(r['outcome'] for r in shell_a)==Counter(settled=58,upright_unsettled=22,invalid_incomplete=1)
    assert all(np.array_equal(r['case']['initial_qvel'],np.zeros(9)) for r in shell_a)

    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'svg.fonttype':'none','pdf.fonttype':42,
        'axes.spines.top':False,'axes.spines.right':False,'axes.labelcolor':NAVY,'text.color':NAVY,
        'xtick.color':NAVY,'ytick.color':NAVY,'axes.titleweight':'bold'})
    fig=plt.figure(figsize=(7.6,14),facecolor='white')
    fig.text(.04,.979,'Results: recovery, contact & preview',fontsize=19,fontweight='bold',va='top')
    fig.text(.04,.951,'Unchanged native controller • simulated recovery + one recorded Mars route',fontsize=10)

    def section(y,text):
        fig.add_artist(Rectangle((.025,y-.024),.95,.028,transform=fig.transFigure,facecolor=NAVY))
        fig.text(.04,y-.010,text,color='white',fontsize=12,fontweight='bold',va='center')

    section(.928,'1   Recovery depends on the starting support and lean direction')
    fig.text(.045,.883,'299 / 321 valid tilt starts recovered within 10 s',fontsize=16,fontweight='bold')
    fig.text(.045,.865,'22 stayed upright but unsettled • no falls • 3 invalid simulator startups',fontsize=10)
    ax=fig.add_axes([.105,.652,.37,.185])
    style={'settled':(GREEN,'s'),'upright_unsettled':(ORANGE,'s'),'invalid_incomplete':(INK,'x')}
    for outcome,(color,marker) in style.items():
        group=[r['case'] for r in shell_a if r['outcome']==outcome]
        ax.scatter([r['roll_deg'] for r in group],[r['pitch_deg'] for r in group],
                   s=46,color=color,marker=marker,linewidths=1.6 if marker=='x' else 0,zorder=3)
    for label,cid in zip(['A','B'],selected_ids):
        c=source_rows[cid]['case'];ax.annotate(label,(c['roll_deg'],c['pitch_deg']),xytext=(5,5),
                 textcoords='offset points',fontsize=10,fontweight='bold',color=INK)
    ax.set(xlim=(-9,9),ylim=(-9,9),xlabel='Initial roll (deg)',ylabel='Initial pitch (deg)',title='Shell A: sampled recovery')
    ax.set_xticks([-8,-4,0,4,8]);ax.set_yticks([-8,-4,0,4,8]);ax.tick_params(labelsize=9)
    ax.set_title('Shell A: sampled recovery',fontsize=10,pad=8)
    ax.set_axisbelow(True);ax.grid(alpha=.13)
    tilt_ax=fig.add_axes([.645,.755,.315,.082])
    goal_ax=fig.add_axes([.645,.652,.315,.073])
    for curve,color,label in zip(curves,[GREEN,ORANGE],['A','B']):
        tilt_ax.plot(curve['time_s'],curve['tilt_deg'],color=color,lw=1.6,label=label)
        goal_ax.plot(curve['time_s'],curve['goal_mm'],color=color,lw=1.6,label=label)
    for a,bound in [(tilt_ax,.5),(goal_ax,20.)]:
        a.axhline(bound,color='#b43a48',ls='--',lw=.9);a.axvspan(8,10,color=NAVY,alpha=.05)
        a.set_xlim(0,10);a.set_xticks([0,5,10]);a.tick_params(labelsize=8.6);a.grid(alpha=.13)
    tilt_ax.set(ylabel='Tilt (deg)',ylim=(0,4.8));tilt_ax.set_xticklabels([])
    tilt_ax.set_title('Same 4.47° starting tilt',fontsize=10,pad=8)
    goal_ax.set(ylabel='Goal error (mm)',xlabel='Time (s)',ylim=(0,30))
    tilt_ax.set_yticks([0,2,4]);goal_ax.set_yticks([0,20])
    for a in [tilt_ax,goal_ax]:a.xaxis.label.set_size(9);a.yaxis.label.set_size(9)
    fig.text(.60,.611,'A: (−4°, −2°)   B: (−2°, −4°)',fontsize=9)
    handles=[Line2D([],[],marker='s',ls='',color=GREEN,label='Recovered',ms=6),
             Line2D([],[],marker='s',ls='',color=ORANGE,label='Upright, unsettled',ms=6),
             Line2D([],[],marker='x',ls='',color=INK,label='Startup gap',ms=6)]
    fig.legend(handles=handles,loc='center left',bbox_to_anchor=(.035,.611),frameon=False,
               ncol=1,fontsize=8.8,borderaxespad=0,labelspacing=.25)
    fig.text(.045,.575,'Recovered / valid: shell A 58/80 • shell B 80/80 • belt A 80/80 • belt B 81/81',fontsize=9.3)
    fig.text(.045,.557,f'Among 299 successful tilt runs: median settling {median:.2f} s; 95th percentile {p95:.2f} s.',fontsize=9.6,fontweight='bold')
    fig.text(.045,.536,'Final 2 s requirements: tilt <0.5°, goal <20 mm, XY speed <20 mm/s,',fontsize=9.4)
    fig.text(.045,.521,'body rotation <0.05 rad/s. Settling = first time all bounds hold through 10 s.',fontsize=9.4)
    fig.text(.045,.506,'Other initial physical states nominal; requested speeds zero • flat plane, g = 9.81 m/s².',fontsize=9.4)
    fig.text(.045,.491,'No guarantee between samples. A/B are posthoc examples; shaded time is the final 2 s.',fontsize=9.1)

    section(.466,'2   Contact estimates are accurate, with harder support transitions')
    fig.text(.045,.418,f"Point error: {est['point_error_mm']['rmse']:.2f} mm RMS   |   {est['point_error_mm']['p95']:.2f} mm at 95th percentile",fontsize=14,fontweight='bold',color=BLUE)
    fig.text(.045,.397,'Correct dominant support label (including no support):',fontsize=10)
    agreement=fig.add_axes([.365,.329,.49,.054])
    agreement_values=100*np.array([est['all_rows_dominant_class_accuracy'],est['transition_window_accuracy']])
    agreement.barh([1,0],agreement_values,height=.56,color=[BLUE,'#7c9fba'])
    agreement.set_xlim(0,104);agreement.set_ylim(-.55,1.55)
    agreement.set_yticks([1,0],['All recorded samples','Near transitions*'],fontsize=9.3)
    agreement.set_xticks([]);agreement.spines['bottom'].set_visible(False);agreement.spines['left'].set_visible(False)
    agreement.tick_params(axis='y',length=0,pad=8)
    for y,value in zip([1,0],agreement_values):agreement.text(value+1,y,f'{value:.2f}%',va='center',fontsize=10,fontweight='bold')
    fig.text(.045,.309,f"Point errors: {est['both_loaded_rows']:,} both-loaded rows. Label agreement: all {contact['rows']:,} rows.",fontsize=9.2)
    fig.text(.045,.294,f"*{est['transition_window_rows']:,} rows within ±120 ms of support changes; both bars include no-support labels.",fontsize=9.2)
    fig.text(.045,.279,'Load threshold >0.05 N • ideal simulated motion measurements • one 1052.6 s route.',fontsize=9.2)

    section(.251,'3   Preview catches more activations than held geometry')
    preview_ax=fig.add_axes([.30,.117,.44,.086])
    preview_ax.barh([2,1,0],[100*s['recall'] for s in chosen],height=.58,color=['#a8b5c2',GREEN,'#7ca99e'])
    preview_ax.set_yticks([2,1,0],['Current geometry','Preview geometry','Inferred load held'],fontsize=9.2)
    preview_ax.set_xlim(0,68);preview_ax.set_xticks([0,20,40,60]);preview_ax.tick_params(axis='x',labelsize=9)
    preview_ax.set_xlabel('Upcoming activations detected (%)',fontsize=9.4)
    preview_ax.spines['left'].set_visible(False);preview_ax.tick_params(axis='y',length=0)
    preview_ax.set_axisbelow(True);preview_ax.grid(axis='x',alpha=.13)
    for y,s in zip([2,1,0],chosen):
        preview_ax.text(100*s['recall']+1.2,y,f"{100*s['recall']:.1f}%",va='center',fontsize=9.2)
        preview_ax.text(1.27,y,str(s['fp']),transform=preview_ax.get_yaxis_transform(),ha='center',va='center',fontsize=11,fontweight='bold')
    preview_ax.text(1.27,1.08,'False alarms',transform=preview_ax.transAxes,ha='center',fontsize=9.3,fontweight='bold')
    fig.text(.045,.071,'282 positive / 15,669 eligible queries on initially unloaded parts; load >0.05 N.',fontsize=9.2)
    fig.text(.045,.056,'Per-part horizon 7.5–120 ms • one Mars route • correlated samples, not independent events.',fontsize=9.2)
    fig.text(.045,.036,'More activations detected than current geometry, but 68 versus 22 false alarms.',fontsize=10,fontweight='bold')
    fig.text(.045,.020,'Whether preview improves closed-loop control has not been tested.',fontsize=9.6)
    for ext in ['pdf','svg','png']:fig.savefig(out/f'poster_results_column.{ext}',dpi=240)
    plt.close(fig)

    box=plt.figure(figsize=(7.6,3.0),facecolor='white')
    box.add_artist(Rectangle((.025,.84),.95,.12,transform=box.transFigure,facecolor=NAVY))
    box.text(.045,.90,'Methods: LQR cost and local Lyapunov analysis',color='white',fontsize=13,fontweight='bold',va='center')
    box.text(.05,.70,r'$J=\sum_{k=0}^{\infty}\left(z_k^\mathsf{T}Q_c z_k+v_k^\mathsf{T}R v_k\right)$',fontsize=15)
    box.text(.62,.70,'Error + actuator effort\naccumulated over time',fontsize=10,va='center')
    box.text(.05,.53,r'$V(z)=z^\mathsf{T}Pz$',fontsize=15)
    box.text(.38,.53,r'$\Delta V=-z^\mathsf{T}(Q_c+K_c^\mathsf{T}RK_c)z<0\quad(z\ne0)$',fontsize=13)
    box.text(.05,.39,'z: scaled reachable-state error; v: normalized input deviation.',fontsize=10)
    residual=theory['summary']['lyapunov_max_relative_residual']
    box.text(.05,.27,f"{theory['accepted_design_points']} retained local models • 5 ms update • identity residual ≤{residual:.2e}",fontsize=10.5,fontweight='bold')
    box.text(.05,.15,'Fixed reduced linear models; neutral full-state modes remain.',fontsize=10)
    box.text(.05,.06,'A common Lyapunov function and a certified nonlinear ROA are not established.',fontsize=10)
    for ext in ['pdf','svg','png']:box.savefig(out/f'methods_theory_box.{ext}',dpi=240)
    plt.close(box)
    displayed=dict(iteration='I-119',scope='Synthesis of existing evidence; no new physical episodes or causal intervention.',
        recovery_tilt=dict(planned=324,valid=321,recovered=299,upright_unsettled=22,startup_invalid=3,falls=0,
            support_recovered_valid={s:[recovery['per_support'][s]['tilt_view_outcomes'].get('settled',0),recovery['per_support'][s]['valid_tested_tilt_starts']] for s in ['shell_A','shell_B','belt_A','belt_B']},
            conditional_successful_settling=dict(n=299,median_s=median,p95_s=p95,definition=settling['settling_definition'])),
        example_cases=selected_ids,example_selection_posthoc=True,
        contact=dict(point_rmse_mm=est['point_error_mm']['rmse'],point_p95_mm=est['point_error_mm']['p95'],
            both_loaded_n=est['both_loaded_rows'],both_loaded_agreement_supporting_only=est['both_loaded_dominant_class_accuracy'],
            displayed_label_agreement_n=contact['rows'],displayed_label_agreement_all_rows=est['all_rows_dominant_class_accuracy'],
            transition_n=est['transition_window_rows'],transition_agreement=est['transition_window_accuracy'],low_load_rows=est['truth_unloaded_rows']),
        preview={name:score for name,score in zip(names,chosen)},
        theory=dict(retained_models=theory['accepted_design_points'],lyapunov_max_relative_residual=residual),
        source=bind(source),inputs=[bind(p) for p in paths.values()],bound_raw_examples=[bind(p) for p in raw_paths],new_physics_episodes=0)
    dump(out/'displayed_values.json',displayed)
    dump(out/'artifact_manifest.json',dict(iteration='I-119',files=[bind(p) for p in sorted(out.iterdir()) if p.is_file()]))
    print(json.dumps(dict(status='rendered',output=str(out),new_physics_episodes=0),indent=2))


if __name__=='__main__':main()
