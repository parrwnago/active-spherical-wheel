"""I89 prospective holding-feedforward contribution diagnostic; no physics runs."""
from datetime import datetime,timezone
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from core import ROOT,I86_PATH,base,legacy,state_index,state_window,endpoint_kinematics,compare_endpoints,command_ledger,descriptive_resolution,first_changed_row

HERE=Path(__file__).resolve().parent
RECOVERY=ROOT/'results/recovery_assessment_20261128/evaluation/core.py'
RECOVERY_DEFS=ROOT/'results/recovery_assessment_20261128/protocol/definitions.json'
MODEL=ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror/model.xml'
PRECISION=Path('child/campaign/runs/eight_m100_N/precision.npz')
COMMANDS=['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command',
    'exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta','exact_clipping_command_delta']
BLOCKS=[('XY_position',0,2),('height',2,3),('roll_pitch_attitude',3,5),('heading_position',5,6),
    ('derived_rolling_shaft_error',6,7),('cyclic_shell_position',7,9),('body_linear_velocity',9,12),
    ('body_angular_velocity',12,15),('shaft_velocity',15,16),('shell_velocities',16,18)]


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def binding(path):return dict(bytes=Path(path).stat().st_size,sha256=sha(path))
def save(path,value):
    with Path(path).open('x') as f:json.dump(legacy.clean(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def arrays(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def source_map():
    paths=[Path(__file__),HERE/'core.py',HERE/'test_core.py',HERE/'definitions.json',I86_PATH,
        base.LEGACY_PATH,RECOVERY,RECOVERY_DEFS,ROOT/'src/spherical_wheel/contact_sensing.py']
    return {str(p.relative_to(ROOT)):sha(p) for p in paths}


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    receipt=dict(iteration='I-89',utc=datetime.now(timezone.utc).isoformat(),source_sha256=source_map(),
        input_sha256={str(MODEL.relative_to(ROOT)):sha(MODEL)},new_campaign_arrays_read=False,physics_run=False,
        scope='Prospective N/H holding-output diagnostic; source/rules fixed before new physics/arrays. No controller cure/acceptance score.')
    save(out/'registration.json',receipt)
    for name in ['analyze.py','core.py','test_core.py','definitions.json']:shutil.copy2(HERE/name,out/name)
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),sha256=sha(out/'registration.json'))))


def check_registration():
    p=HERE/'registered_stage01/registration.json';r=json.loads(p.read_text())
    assert r['source_sha256']==source_map(),'I89 analysis source/rules changed'
    for name,h in r['input_sha256'].items():assert sha(ROOT/name)==h,name
    return p


def control_reduction(raw,holding,definitions):
    t=raw['time_s'];lo,hi=definitions['trace_window_s'];ids=state_window(t,lo,hi)
    names=['time_s','exact_qpos','exact_qvel','exact_reference_quat','exact_reference_xy',
        'exact_reference_velocity_m_s','exact_estimated_normal','exact_estimated_support_loads_N',
        'exact_feedback_reference_qvel','exact_reference_qvel','exact_requested','exact_applied',
        'exact_input_bounds','exact_previous_applied','exact_feedback_gain','exact_error',*COMMANDS]
    r={name:raw[name][ids] for name in names}
    spec=importlib.util.spec_from_file_location('i89_fixed_recovery_math',RECOVERY)
    recovery=importlib.util.module_from_spec(spec);spec.loader.exec_module(recovery)
    signals=recovery.signals(r,json.loads(RECOVERY_DEFS.read_text()))
    blocks={name:-np.einsum('nij,nj->ni',r['exact_feedback_gain'][:,:,lo:hi],r['exact_error'][:,lo:hi]) for name,lo,hi in BLOCKS}
    checks=command_ledger(r,COMMANDS)
    if max(v for k,v in checks.items() if k!='box_clipping_identity')>definitions['integrity_tolerance']['command_ledger_abs'] or not checks['box_clipping_identity']:
        raise AssertionError('Actual command ledger/clipping reconstruction failed')
    if not np.array_equal(holding['time_s'],raw['time_s']):raise AssertionError('Holding sidecar clock differs')
    for side,key in [('raw_qpos','exact_qpos'),('raw_qvel','exact_qvel'),('applied','exact_applied'),('requested','exact_requested'),
                     ('used_support_command','exact_support_command'),('native_reference_quat','exact_reference_quat')]:
        if not np.array_equal(holding[side],raw[key]):raise AssertionError('Holding export/actual precision differs: '+side)
    for name in ['native_support_command','used_support_command','holding_delta','hold_active','anchor_captured','anchor_support_command']:
        r['holding__'+name]=holding[name][ids]
    if not np.allclose(r['holding__used_support_command']-r['holding__native_support_command'],r['holding__holding_delta'],rtol=0,atol=1e-12):
        raise AssertionError('Holding delta ledger fails')
    r['reference_up']=np.asarray([legacy.quat_matrix(q)[:,2] for q in r['exact_reference_quat']])
    return r,signals,blocks,checks


def state_snapshot(control,signals,sub,target):
    i=state_index(control['time_s'],target);j=state_index(sub['time_s'],target)
    return dict(time_s=float(control['time_s'][i]),root_velocity_m_s=control['exact_qvel'][i,:3],
        COM_velocity_m_s=sub['COM_velocity_after'][j],root_position_m=control['exact_qpos'][i,:3],
        path_distance_m=float(signals['intended_distance_m'][i]),native_up_error_deg=float(signals['own_up_error_deg'][i]),
        absolute_tilt_deg=float(signals['absolute_tilt_deg'][i]),spatial_velocity_error_m_s=float(signals['spatial_velocity_error_m_s'][i]),
        normal=control['exact_estimated_normal'][i],desired_up=control['reference_up'][i],
        preceding_hold_start_s=float(control['time_s'][i-1]),
        preceding_held_command=control['exact_previous_applied'][i],
        preceding_hold_support_command=control['exact_support_command'][i-1],
        preceding_hold_LQR_command=control['exact_lqr_command'][i-1],
        new_command_after_state=control['exact_applied'][i],
        native_support_command=control['holding__native_support_command'][i],used_support_command=control['exact_support_command'][i],
        lqr_command=control['exact_lqr_command'][i],holding_delta=control['holding__holding_delta'][i])


def window_motion(control,signals,lo,hi):
    ids=state_window(control['time_s'],lo,hi);duration=np.r_[np.diff(control['time_s']),0.]
    held=(control['time_s']>=lo-1e-9)&(control['time_s']<hi-1e-9)
    clipping=np.any(abs(control['exact_requested'])>control['exact_input_bounds']+1e-12,axis=1)
    result=dict(state_samples=len(ids),held_clipping_duration_s=float(duration[held&clipping].sum()))
    for key in ['spatial_velocity_error_m_s','intended_distance_m','own_up_error_deg','absolute_tilt_deg','world_z_rate_rad_s']:
        a=abs(signals[key][ids]);j=int(np.argmax(a))
        result[key]=dict(maximum=float(a[j]),rms=float(np.sqrt(np.mean(a*a))),peak_time_s=float(control['time_s'][ids[j]]))
    return result


def endpoint_delta(n,h):
    keys=['root_velocity_m_s','COM_velocity_m_s','root_position_m','path_distance_m','native_up_error_deg','absolute_tilt_deg','spatial_velocity_error_m_s']
    return {key:np.asarray(h[key])-np.asarray(n[key]) for key in keys}


def exact_prefix(n,h,subn,subh,first,definitions):
    through=len(n['time_s']) if first is None else first+1
    state_keys=['time_s','exact_qpos','exact_qvel','exact_previous_applied','exact_observer_wrench',
        'exact_observer_generalized','exact_observer_interval_mean','truth_time_s','truth_patch_loads_N','truth_patch_points_m','truth_patch_contact_counts']
    exact=lambda a,b:a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()
    for key in state_keys:assert exact(n[key][:through],h[key][:through]),key
    endpoint=definitions['active_window_s'][0]
    k=state_index(n['time_s'],endpoint)+1
    for key in n:assert exact(n[key][:k],h[key][:k]),'Pre-entry all79 mismatch '+key
    cutoff=float(n['time_s'][first]) if first is not None else definitions['trace_window_s'][1]
    sn=np.flatnonzero(subn['time_s']<=cutoff+1e-9);sh=np.flatnonzero(subh['time_s']<=cutoff+1e-9)
    for key in ['time_s','root_velocity_after','COM_velocity_after','force_all','pressure_family','held_input']:
        assert exact(subn[key][sn],subh[key][sh]),'Pre-first-change substep mismatch '+key
    return dict(all79_through_anchor_exact=True,prefix_rows=k,state_observer_through_first_command_exact=True,
        common1ms_physics_through_first_command_exact=True,common_substep_rows=len(sn),first_applied_difference_index=first,
        first_applied_difference_time_s=None if first is None else float(n['time_s'][first]))


def plot_report(out,cases,definitions):
    start,end=definitions['active_window_s'];colors={'N':'tab:blue','H':'tab:orange'}
    fig,axes=plt.subplots(6,1,figsize=(12,14),sharex=True)
    for arm,c in cases.items():
        ctl,s,sub=c['control'],c['signals'],c['sub'];t=ctl['time_s'];color=colors[arm]
        axes[0].plot(t,1000*s['spatial_velocity_error_m_s'],label=arm,color=color)
        axes[1].plot(t,1000*s['intended_distance_m'],label=arm,color=color)
        axes[2].plot(t,s['own_up_error_deg'],label=arm,color=color)
        axes[3].plot(sub['time_s'],sub['root_velocity_after'][:,0],label=arm+' wheel X',color=color)
        axes[3].plot(sub['time_s'],sub['COM_velocity_after'][:,0],label=arm+' COM X',color=color,ls=':')
        axes[4].plot(t,ctl['holding__native_support_command'][:,0],label=arm+' current native holding',color=color,ls=':')
        axes[4].plot(t,ctl['exact_support_command'][:,0],label=arm+' used holding',color=color)
        axes[5].plot(t,ctl['exact_applied'][:,0],label=arm+' shaft',color=color)
        axes[5].plot(t,ctl['exact_applied'][:,1],label=arm+' shell A',color=color,ls='--')
    axes[0].axhline(20,color='gray',ls='--');axes[1].axhline(20,color='gray',ls='--');axes[2].axhline(2,color='gray',ls='--')
    labels=['Spatial velocity error\n(mm/s)','Intended path distance\n(mm)','Native desired-up error\n(degrees)','World velocity\n(m/s)','Shaft holding torque\n(N m)','Actual torque\n(N m)']
    for ax,label in zip(axes,labels):
        ax.set_ylabel(label);ax.legend(ncol=2,fontsize=8);ax.grid(alpha=.25);ax.set_xlim(105.5,106.1)
        ax.axvspan(start,end,alpha=.12,color='orange');ax.axvline(end,color='k',ls='--',lw=.8)
    axes[-1].set_xlabel('Physical time (s); shaded hold, dashed105.635 state is BEFORE release acts')
    fig.suptitle('I-89:100 ms holding-feedforward output hold; native angle/LQR/observer stay live\nFresh N/H prefixes,0.60 m/s belt bounds. Diagnostic only, not a tested fix.')
    fig.tight_layout(rect=(0,0,1,.95));fig.savefig(out/'holding_response.png',dpi=150)
    fig2,ax=plt.subplots(4,1,figsize=(12,12),sharex=True)
    for arm,c in cases.items():
        sub,ctl=c['sub'],c['control'];color=colors[arm]
        ax[0].plot(sub['time_s'],sub['force_all_fixed_basis'][:,0],color=color,label=arm+' ground fixed downhill')
        ax[0].plot(sub['time_s'],sub['COM_required_force_fixed_basis'][:,0],color=color,ls=':',label=arm+' net COM momentum rate')
        ax[1].plot(sub['time_s'],sub['pressure_family'][:,0],color=color,label=arm+' shell A pressure')
        ax[2].plot(ctl['time_s'],ctl['exact_lqr_command'][:,0],color=color,label=arm+' shaft LQR')
    n,h=cases['N']['control'],cases['H']['control'];t=n['time_s']
    for key,label in [('exact_support_command','H-N holding'),('exact_lqr_command','H-N LQR'),('exact_requested','H-N total request')]:
        ax[3].plot(t,h[key][:,0]-n[key][:,0],label=label)
    for a,label in zip(ax,['Fixed-axis force\n(N)','Positive shell-A load\n(N)','Shaft LQR contribution\n(N m)','Closed-loop arm difference\nshaft (N m)']):
        a.set_ylabel(label);a.legend(ncol=2,fontsize=8);a.grid(alpha=.25);a.set_xlim(105.5,106.3)
        a.axvspan(start,end,alpha=.12,color='orange');a.axvline(end,color='k',ls='--',lw=.8)
    ax[-1].set_xlabel('Physical time (s); H-N component differences are not independent physical causes')
    fig2.suptitle('I-89 force/command accounting\nGround plus gravity closes whole-COM momentum; wheel-centre relative motion is separate.')
    fig2.tight_layout(rect=(0,0,1,.94));fig2.savefig(out/'force_and_command_ledger.png',dpi=150)
    with PdfPages(out/'holding_diagnostic.pdf') as pdf:pdf.savefig(fig);pdf.savefig(fig2)
    plt.close(fig);plt.close(fig2)


def analyze(args):
    registration=check_registration();definitions=json.loads((HERE/'definitions.json').read_text())
    seal=args.seal.resolve();seal_data=json.loads(seal.read_text())
    # Every physical input is checked against the root seal before reading arrays.
    base_dir=ROOT/seal_data.get('relative_base',str(args.runs.resolve().parents[1].relative_to(ROOT)))
    inputs=[seal,MODEL,registration];runs={arm:args.runs.resolve()/arm for arm in ['N','H']}
    for run in runs.values():inputs.extend([run/'substeps.npz',run/PRECISION,run/'holding.npz',run/'outcome.json'])
    for p in inputs:
        if p==seal or p==MODEL or p==registration:continue
        name=str(p.relative_to(base_dir));expected=seal_data['files'][name]
        assert binding(p)==expected,name
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    save(out/'registered_before_arrays.json',dict(iteration='I-89',utc=datetime.now(timezone.utc).isoformat(),
        preregistration=str(registration.relative_to(ROOT)),source_sha256=source_map(),
        input_bindings={str(p.relative_to(ROOT)):binding(p) for p in inputs},scope='Arrays opened only after this receipt; no source/rule/floor tuning.'))
    cases={};properties,gravity=base.model_properties(MODEL)
    for arm,run in runs.items():
        raw,trace,holding=arrays(run/PRECISION),arrays(run/'substeps.npz'),arrays(run/'holding.npz')
        sub,meta=base.reduce_trace(trace,raw,properties,gravity,definitions)
        meta.pop('no_controller_intervention',None);meta['holding_intervention']=(arm=='H')
        intervals=base.interval_arrays(sub,trace,raw,definitions)
        ctl,signals,blocks,ledger=control_reduction(raw,holding,definitions)
        windows=base.window_balance(sub,definitions)
        motion={name:window_motion(ctl,signals,*limits) for name,limits in definitions['comparison_windows_s'].items()}
        snapshots=[state_snapshot(ctl,signals,sub,t) for t in definitions['snapshot_times_s']]
        closure={name:base.vector_stats(sub['residual_'+name]) for name in ['all','admitted','native']}
        cases[arm]=dict(raw=raw,trace=trace,holding=holding,sub=sub,intervals=intervals,control=ctl,signals=signals,
            metadata=meta,command_ledger=ledger,windows=windows,window_motion=motion,snapshots=snapshots,force_closure=closure)
        np.savez_compressed(out/(arm+'_substeps.npz'),**sub)
        np.savez_compressed(out/(arm+'_intervals.npz'),**intervals)
        np.savez_compressed(out/(arm+'_control.npz'),**ctl,**{'derived__'+k:v for k,v in signals.items()},**{'lqr_block__'+k:v for k,v in blocks.items()})
    n,h=cases['N'],cases['H'];assert np.array_equal(n['metadata']['fixed_basis_rows_down_cross_normal'],h['metadata']['fixed_basis_rows_down_cross_normal'])
    first=first_changed_row(n['raw'],h['raw'],'exact_applied')
    prefix=exact_prefix(n['raw'],h['raw'],n['sub'],h['sub'],first,definitions)
    start,end=definitions['active_window_s']
    endpoint={arm:state_snapshot(c['control'],c['signals'],c['sub'],end) for arm,c in cases.items()}
    entry={arm:state_snapshot(c['control'],c['signals'],c['sub'],start) for arm,c in cases.items()}
    delta=endpoint_delta(endpoint['N'],endpoint['H'])
    kin={arm:endpoint_kinematics(c['sub'],start,end) for arm,c in cases.items()}
    first_hold=None
    if first is not None:
        tc=n['raw']['time_s'];end_first=float(tc[first]+definitions['control_dt_s'])
        effects={arm:state_snapshot(c['control'],c['signals'],c['sub'],end_first) for arm,c in cases.items()}
        before_differences={key:h['raw'][key][first]-n['raw'][key][first] for key in COMMANDS}
        # At first branch command the actual measured state/K/error are still equal;
        # direct PRE-sync request difference must be solely holding output.
        pre=sum(before_differences[key] for key in COMMANDS[:4])
        assert np.max(abs(pre-before_differences['exact_support_command']))<=1e-10
        first_hold=dict(command_start_s=float(tc[first]),interval_end_s=end_first,
            command_block_differences_H_minus_N=before_differences,endpoint_H_minus_N=endpoint_delta(effects['N'],effects['H']),
            state_K_error_common_before_new_command=True,direct_pre_sync_difference_only_holding=True)
    summary_cases={arm:{key:c[key] for key in ['metadata','command_ledger','windows','window_motion','snapshots','force_closure']} for arm,c in cases.items()}
    report=dict(iteration='I-89',status='completed causal diagnostic; no accepted fix',definitions=definitions,
        cases=summary_cases,common_prefix=prefix,comparisons=dict(primary_entry=entry,primary_endpoint=endpoint,
            primary_endpoint_H_minus_N=delta,active_velocity_changes=kin,active_velocity_change_H_minus_N=compare_endpoints(kin['N'],kin['H']),
            first_changed_hold=first_hold,descriptive_resolution=descriptive_resolution(delta,definitions['descriptive_resolution_floors'])),
        classification='Holding-output contribution measured. This is not a controller acceptance test; compare native balance/path as well as velocity.',
        no_full_route_recovery_claim=True,no_controller_adoption=True,limitations=definitions['causal_limit'])
    save(out/'report.json',report);plot_report(out,cases,definitions);check_registration()
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(legacy.clean(dict(output=str(out),primary_endpoint_H_minus_N=delta,resolution=report['comparisons']['descriptive_resolution'],first_changed_time_s=prefix['first_applied_difference_time_s'])),indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true')
    p.add_argument('--runs',type=Path);p.add_argument('--seal',type=Path);p.add_argument('--output',type=Path);p.add_argument('--registration',type=Path)
    a=p.parse_args()
    if a.register_only:register();return
    if any(getattr(a,k) is None for k in ['runs','seal','output']):p.error('Require --runs --seal --output')
    analyze(a)


if __name__=='__main__':main()
