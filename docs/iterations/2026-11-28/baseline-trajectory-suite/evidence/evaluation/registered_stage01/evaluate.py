"""I91 prospective fixed-native trajectory screen from closed Gazebo records."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,shutil,traceback
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from core import ROOT,LEGACY_PATH,summarize

HERE=Path(__file__).resolve().parent
BASE=HERE.parent
DEFINITIONS=HERE/'definitions.json'


def binding(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    if isinstance(v,Path):return str(v)
    return v


def save(path,value):
    with Path(path).open('x') as f:json.dump(clean(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def source_map():
    paths=[HERE/name for name in ['core.py','evaluate.py','test_core.py','definitions.json']]+[LEGACY_PATH]
    return {str(p.relative_to(ROOT)):binding(p)['sha256'] for p in paths}


def register():
    before=json.loads((HERE/'definitions_registered_stage01/registration.json').read_text())
    assert before['definitions_sha256']==binding(DEFINITIONS)['sha256'],'Prospective definitions changed'
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    save(out/'registration.json',dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),source_sha256=source_map(),
        definitions_prephysics_receipt=str((HERE/'definitions_registered_stage01/registration.json').relative_to(ROOT)),
        definitions_sha256=before['definitions_sha256'],new_campaign_arrays_opened=False,
        scope='Definitions fixed before physics; final analysis implementation registered before any new outcome arrays, not claimed prephysics code.'))
    for name in ['core.py','evaluate.py','test_core.py','definitions.json']:shutil.copyfile(HERE/name,out/name)
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),**binding(out/'registration.json'))))


def check_registration():
    path=HERE/'registered_stage01/registration.json';reg=json.loads(path.read_text())
    assert reg['source_sha256']==source_map(),'Frozen evaluation source changed'
    assert reg['definitions_sha256']==json.loads((HERE/'definitions_registered_stage01/registration.json').read_text())['definitions_sha256']
    return path


def input_paths(runs,case):
    outer=runs/case;inner=outer/'child/campaign/runs'/case
    return dict(precision=inner/'precision.npz',summary=inner/'summary.json',provenance=inner/'provenance.json',outcome=outer/'outcome.json',capacity=outer/'capacity_receipt.json')


def verify_inputs(runs,seal_path,defs):
    seal=json.loads(seal_path.read_text());base=ROOT/seal['relative_base'];paths={};inputs=[seal_path];issues={}
    for case in defs['case_order']:
        group=input_paths(runs,case);paths[case]=group;issues[case]=[]
        for name,path in group.items():
            key=str(path.resolve().relative_to(base.resolve()));expected=seal['files'].get(key)
            if not path.is_file() or expected is None:issues[case].append('Missing/unsealed '+name);continue
            if binding(path)!=expected:issues[case].append('Changed '+name);continue
            inputs.append(path)
    return paths,inputs,issues


def arrays(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def invalid_case(case,issues):
    from core import stats
    keys=['goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s']
    return dict(case_id=case,route_id=case.split('_')[0],artifacts_available=False,completed=False,failure=issues,rows=0,
        integrity={'required_closed_artifacts':False},evidence_valid=False,performance_passed=False,decision='INVALID_EVIDENCE',
        tracking={k:None for k in ['moving_timed_rms_m','full_timed_peak_m','moving_geometric_rms_m','moving_geometric_peak_m','final_goal_error_m']},
        settling=dict(position_speed_balance_passed=False,total_angular_rotation_passed=False,required_settling_passed=False,
            historical_world_z_four_condition_passed=False,final2s={k:stats([]) for k in keys}),performance_checks=[])


def aggregate(cases,defs):
    present=set(cases)==set(defs['case_order']);outputs=present and all(c.get('artifacts_available',True) for c in cases.values());valid=outputs and all(c['evidence_valid'] for c in cases.values())
    passed=valid and all(c['performance_passed'] for c in cases.values())
    return dict(decision='INVALID_EVIDENCE' if not valid else 'PASS_FIXED_BASELINE_SCREEN' if passed else 'LIMITATIONS_REMAIN',
        all_registered_case_ids_reported=present,all_case_outputs_present=outputs,evidence_valid=valid,all_nine_primary_passed=passed,
        completed_cases=sum(c['completed'] and c['failure'] is None for c in cases.values()),
        practical_case_passes=sum(c['performance_passed'] for c in cases.values()),
        position_speed_balance_settled=sum(c['settling']['position_speed_balance_passed'] for c in cases.values()),
        required_total_angular_settled=sum(c['settling']['required_settling_passed'] for c in cases.values()),
        historical_world_z_four_condition_settled=sum(c['settling']['historical_world_z_four_condition_passed'] for c in cases.values()),
        failed_case_ids=[k for k,c in cases.items() if not c['performance_passed']],
        scope='All nine fixed-baseline cases retained; user visual acceptability and project stopping decision remain separate.')


def plots(out,cases,signals,defs):
    colors={'m100':'tab:blue','p030':'tab:orange','p090':'tab:green'}
    with PdfPages(out/'baseline_trajectory_suite.pdf') as pdf:
        for route in defs['routes']:
            fig,ax=plt.subplots(3,2,figsize=(13,12));path=None
            for case in defs['case_order']:
                if not case.startswith(route+'_'):continue
                if case not in signals:continue
                row=cases[case];s=signals[case];tag=case.split('_')[1];color=colors[tag];label=case
                t=s['time_s'];path=s['path_xy']
                ax[0,0].plot(s['xy'][:,0],s['xy'][:,1],color=color,label=label)
                ax[0,1].plot(t,1000*s['timed_error_m'],color=color,label=tag+' timed')
                ax[0,1].plot(t,1000*s['geometric_error_m'],color=color,ls=':',label=tag+' path')
                ax[1,0].plot(t,s['native_up_error_deg'],color=color,label=tag+' up')
                ax[1,0].plot(t,s['absolute_tilt_deg'],color=color,ls=':',label=tag+' tilt')
                ax[1,1].plot(t,s['xy_speed_m_s'],color=color,label=tag)
                ax[2,0].plot(t,np.degrees(s['total_angular_speed_rad_s']),color=color,label=tag+' total')
                ax[2,0].plot(t,np.degrees(s['world_z_speed_abs_rad_s']),color=color,ls=':',label=tag+' world-Z')
                final=s['time_s']>=row['clock']['final_start']-1e-8
                ax[2,1].plot(t[final],np.degrees(s['total_angular_speed_rad_s'][final]),color=color,label=tag)
                for a in ax.flat:
                    if a is not ax[0,0]:a.axvspan(row['clock']['moving_end'],row['clock']['end'],color='gray',alpha=.04)
            if path is not None:ax[0,0].plot(path[:,0],path[:,1],color='black',ls='--',label='planned')
            ax[0,0].set_aspect('equal',adjustable='datalim');ax[0,0].set_xlabel('world X (m)');ax[0,0].set_ylabel('world Y (m)')
            for a,label in [(ax[0,1],'Tracking error (mm)'),(ax[1,0],'Native-up / absolute tilt (deg)'),(ax[1,1],'XY speed (m/s)'),(ax[2,0],'Platform angular speed (deg/s)'),(ax[2,1],'Final 2 s total angular speed (deg/s)')]:a.set_xlabel('physical time (s)');a.set_ylabel(label)
            ax[2,0].axhline(np.degrees(.05),color='black',ls='--');ax[2,1].axhline(np.degrees(.05),color='black',ls='--')
            for a in ax.flat:a.grid(alpha=.25);a.legend(fontsize=7,ncol=2)
            fig.suptitle('I-91 fixed best native baseline | '+route+' | .60 m/s operating belt caps\nSame LQR/observer/feedforward; free heading, full angular settling required. '+', '.join(k+': '+c['decision'] for k,c in cases.items() if k.startswith(route+'_')),fontsize=11)
            fig.tight_layout(rect=(0,0,1,.94));fig.savefig(out/(route+'_comparison.png'),dpi=150);pdf.savefig(fig);plt.close(fig)


def interpretation(out,report):
    lines=['# I-91 fixed-baseline trajectory comparison','',f"Decision: **{report['aggregate']['decision']}**.",'',
        'The controller and operating limits are fixed. These engineering bands are a prospective simulation demonstration screen; visual acceptability remains the user\'s decision. Heading direction is unconstrained, but the user requires physical rotation to stop. Primary settling uses the total platform angular-speed norm, not only world-Z spin.','',
        '| Case | Timed RMS / peak (mm) | Geometric RMS / peak (mm) | Final goal (mm) | Final total speed max (deg/s) | Position/balance stop | Required full stop | Result |',
        '| --- | ---: | ---: | ---: | ---: | --- | --- | --- |']
    fmt=lambda x: 'unavailable' if x is None else f'{x:.2f}'
    for case,c in report['cases'].items():
        tr=c['tracking'];ss=c['settling'];rot=ss['final2s']['total_angular_speed_rad_s']['maximum']
        f=lambda x:None if x is None else 1000*x
        lines.append(f"| {case} | {fmt(f(tr['moving_timed_rms_m']))} / {fmt(f(tr['full_timed_peak_m']))} | {fmt(f(tr['moving_geometric_rms_m']))} / {fmt(f(tr['moving_geometric_peak_m']))} | {fmt(f(tr['final_goal_error_m']))} | {fmt(None if rot is None else np.degrees(rot))} | {ss['position_speed_balance_passed']} | {ss['required_settling_passed']} | {c['decision']} |")
    lines+=['','Every case and all failed checks remain in report.json. Clipping durations, acceleration, angular motion and recovery-band excursions are retained per case. Global distance at the eight crossing can hide wrong progress; independent timed error is screened too. Goal-hold entry times are measured from the planned hold, not a known physical disturbance onset.','',
        'Completion is separate from acceptance. A failure of the screen does not imply a fall or loss of all tracking; a position/balance stop with continuing spin is reported separately. No trial tuning, phase exclusion or threshold relaxation is allowed.']
    (out/'INTERPRETATION.md').write_text('\n'.join(lines)+'\n')


def evaluate(args):
    registration=check_registration();defs=json.loads(DEFINITIONS.read_text());paths,inputs,issues=verify_inputs(args.runs.resolve(),args.seal.resolve(),defs)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    save(out/'registered_before_arrays.json',dict(iteration='I-91',utc=datetime.now(timezone.utc).isoformat(),source_sha256=source_map(),
        input_bindings={str(p.resolve().relative_to(ROOT)):binding(p) for p in inputs+[registration]},definitions_registered_before_physics=True,missing_or_changed_case_artifacts=issues))
    cases={};all_signals={}
    for case in defs['case_order']:
        if issues[case]:
            cases[case]=invalid_case(case,issues[case]);continue
        try:
            p=paths[case];raw=arrays(p['precision']);summary=json.loads(p['summary'].read_text());outer=json.loads(p['outcome'].read_text())
            route=case.split('_')[0];row,s=summarize(raw,summary,route,defs)
        except (ValueError,KeyError,TypeError,IndexError):
            cases[case]=invalid_case(case,['Unscorable closed case',traceback.format_exc()]);continue
        row.update(case_id=case,phase_rad={'m100':-1.,'p030':.3,'p090':.9}[case.split('_')[1]],outer_outcome=outer)
        row['integrity']['outer_post_run_integrity_passed']=bool(outer['post_run_integrity_passed']);row['integrity']['outer_case_identity']=outer.get('case_id')==case;row['evidence_valid']=all(row['integrity'].values())
        row['decision']='INVALID_EVIDENCE' if not row['evidence_valid'] else 'PASS_FIXED_BASELINE_CASE' if row['performance_passed'] else 'LIMITATIONS_REMAIN'
        cases[case]=row;all_signals[case]=s;np.savez_compressed(out/(case+'_signals.npz'),**s)
    report=dict(iteration='I-91',definitions=defs,aggregate=aggregate(cases,defs),cases=cases,
        no_case_exclusion=True,no_controller_or_default_change=True,no_hardware_evidence=True)
    save(out/'report.json',report);plots(out,cases,all_signals,defs);interpretation(out,report);check_registration()
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(clean(dict(output=out,aggregate=report['aggregate'])),indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true');p.add_argument('--runs',type=Path);p.add_argument('--seal',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register_only:register();return
    if any(getattr(a,k) is None for k in ['runs','seal','output']):p.error('Need runs, seal and output')
    evaluate(a)

if __name__=='__main__':main()
