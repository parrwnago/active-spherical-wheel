"""Frozen prospective I90 one-step prediction adequacy assessment; no dynamics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse
import hashlib
import json
import shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from core import match_indices,derive,summarize

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
OLD=ROOT/'results/holding_feedforward_probe_20261128'
NATIVE=OLD/'campaign/runs/N/child/campaign/runs/eight_m100_N/precision.npz'
TRACE=OLD/'campaign/runs/N/substeps.npz'
OLDSEAL=OLD/'campaign/outputs_sealed.json'


def binding(path):
    p=Path(path);h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    if isinstance(v,Path):return str(v)
    return v


def save(path,value):
    with Path(path).open('x') as f:json.dump(clean(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def source_map():
    return {str((HERE/name).relative_to(ROOT)):binding(HERE/name)['sha256']
            for name in ['core.py','evaluate.py','test_core.py','definitions.json']}


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    value=dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),source_sha256=source_map(),
        input_bindings={str(p.relative_to(ROOT)):binding(p) for p in [NATIVE,TRACE,OLDSEAL]},
        predictions_or_target_arrays_opened=False,scope='Source/rules fixed before local-model prediction outcomes or targetarray reads.')
    save(out/'registration.json',value)
    for name in ['core.py','evaluate.py','test_core.py','definitions.json']:shutil.copyfile(HERE/name,out/name)
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),**binding(out/'registration.json'))))


def check_registration():
    p=HERE/'registered_stage01/registration.json';r=json.loads(p.read_text())
    assert r['source_sha256']==source_map(),'Evaluation source/rules changed'
    for name,b in r['input_bindings'].items():assert binding(ROOT/name)==b,name
    old=json.loads(OLDSEAL.read_text())
    for path in [NATIVE,TRACE]:assert binding(path)==old['files'][str(path.relative_to(OLD))],str(path)
    return p


def read_npz(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def prediction_binding(args):
    seal=json.loads(args.prediction_seal.read_text())
    root=ROOT/seal['relative_base']
    for path in [args.predictions,args.predictions.with_name('calibration.json')]:
        name=str(path.resolve().relative_to(root.resolve()));assert binding(path)==seal['files'][name],name
    return seal


def integrity(prediction,native,defs):
    n=defs['expected_rows'];wanted=defs['nominal_start_s']+np.arange(n)*defs['control_dt_s'];tol=defs['time_tolerance_s']
    i=match_indices(native['time_s'],wanted,tol);j=match_indices(native['time_s'],wanted+defs['control_dt_s'],tol)
    shapes={'time_s':(n,),'source_index':(n,),'end_time_s':(n,),'start_qpos':(n,10),'start_qvel':(n,9),
        'previous_applied':(n,5),'held_command':(n,5),'predicted_qpos':(n,10),'predicted_qvel':(n,9)}
    shape=all(k in prediction and prediction[k].shape==v for k,v in shapes.items())
    if not shape:raise ValueError('Missing/wrong shaped complete prediction rows')
    finite=all(np.isfinite(prediction[k]).all() for k in shapes if k!='source_index')
    success=bool(np.all(prediction.get('prediction_success',np.ones(n,bool))))
    unit=finite and bool(np.all(abs(np.linalg.norm(prediction['predicted_qpos'][:,3:7],axis=1)-1)<=defs['unit_quaternion_tolerance']))
    exact=lambda a,b:a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()
    clock=bool(np.all(abs(prediction['time_s']-native['time_s'][i])<=tol) and np.all(abs(prediction['end_time_s']-native['time_s'][j])<=tol))
    source_indices=bool(np.array_equal(prediction['source_index'],i))
    alignment=all(exact(prediction[k],native[v][i]) for k,v in [('start_qpos','exact_qpos'),('start_qvel','exact_qvel'),('held_command','exact_applied'),('previous_applied','exact_previous_applied')])
    estimates=all(exact(prediction[k],native[v][i]) for k,v in [('estimated_normal','exact_estimated_normal'),('estimated_point','exact_estimated_contact_point_m')])
    gates=dict(complete_shape_and_count=shape,finite_predictions=finite,all_prediction_calls_succeeded=success,
        valid_prediction_quaternions=unit,full_time_grid=clock,source_indices_exact=source_indices,
        exact_state_command_and_previousinput_boundary=alignment,exact_current_estimate_boundary=estimates)
    return i,j,gates


def plot(out,signals,report):
    with PdfPages(out/'local_model_assessment.pdf') as pdf:
        if signals is None:
            fig=plt.figure(figsize=(10,6));fig.text(.08,.9,'I-90: local model screen STOP',fontsize=18)
            fig.text(.08,.78,'A complete finite prediction set was not available. No invalid rows were excluded.',fontsize=11)
            fig.text(.08,.65,json.dumps(report['integrity_gates'],indent=2),family='monospace',fontsize=9)
            pdf.savefig(fig);fig.savefig(out/'local_prediction.png',dpi=150);plt.close(fig);return
        t=signals['end_time_s'];fig,ax=plt.subplots(5,1,figsize=(12,13),sharex=True)
        for k in range(3):
            ax[0].plot(t,1000*signals['actual_velocity_increment'][:,k],label='actual '+str(k))
            ax[0].plot(t,1000*signals['predicted_velocity_increment'][:,k],ls='--',label='predicted '+str(k))
            ax[2].plot(t,signals['actual_angular_world_increment'][:,k],label='actual '+str(k))
            ax[2].plot(t,signals['predicted_angular_world_increment'][:,k],ls='--',label='predicted '+str(k))
        norm=lambda a:np.linalg.norm(a,axis=1)
        ax[1].plot(t,1000*norm(signals['velocity_error']),label='prediction error')
        ax[1].plot(t,1000*norm(signals['actual_velocity_increment']),label='no-change baseline',ls=':')
        ax[3].plot(t,norm(signals['angular_world_error']),label='prediction error')
        ax[3].plot(t,norm(signals['actual_angular_world_increment']),label='no-change baseline',ls=':')
        ax[4].plot(t,signals['up_direction_error_deg'],label='predicted vs actual up')
        ax[4].plot(t,signals['nochange_up_direction_error_deg'],label='constant-velocity up baseline',ls=':')
        labels=['5ms velocity increment\n(mm/s)','Velocity prediction error\n(mm/s)','5ms WORLD angular increment\n(rad/s)','WORLD angular prediction error\n(rad/s)','Body-up direction error\n(degrees)']
        for a,label in zip(ax,labels):a.set_ylabel(label);a.legend(fontsize=8,ncol=3);a.grid(alpha=.3)
        ax[-1].set_xlabel('Physical endpoint time (s), command acted over preceding5ms')
        fig.suptitle('I-90 estimated-plane one-step model screen: '+report['decision']+'\nAll46 holds retained; exact currentstate supplied eachhold; no gain/controller trial.')
        fig.tight_layout(rect=(0,0,1,.95));fig.savefig(out/'local_prediction.png',dpi=150);pdf.savefig(fig);plt.close(fig)


def interpret(out,report):
    lines=['# I-90 local model assessment','',f"Decision: **{report['decision']}**.",'',
        'This assesses a five-millisecond estimated-plane plant prediction at supplied recorded native states. It is not a new controller experiment or proof that the LQR gains cause the recovery excursion.','']
    if report.get('primary'):
        lines+=['| Quantity | Actual increment RMS | Prediction error RMS | Prediction error max |','| --- | ---: | ---: | ---: |']
        for key,label in [('velocity','World linear velocity (m/s)'),('world_angular_velocity','World angular velocity (rad/s)')]:
            r=report['primary'][key];lines.append(f"| {label} | {r['actual_increment']['rms']:.8g} | {r['error']['rms']:.8g} | {r['error']['maximum']:.8g} |")
        r=report['primary']['up_direction_error_deg'];lines+=['',f"Predicted-versus-actual up error: RMS{r['rms']:.8g}°, maximum{r['maximum']:.8g}°."]
    lines+=['','Every registered anchor is retained, including empty-contact solves and load-calibration misses. Calibration is diagnostic and cannot excuse prediction error. Actual/predicted body angular velocities are converted to world axes using each own endpoint attitude.','',
        'A STOP prevents conditional gain redesign under this model. A PASS permits only the next model/gain investigation; it does not validate input derivatives, multistep forecasts, observer/reference feedback or switched-contact stability.','',
        'Evidence: [report](report.json), [plot](local_prediction.png), [PDF](local_model_assessment.pdf), [input/source receipt](registered_before_arrays.json).']
    (out/'INTERPRETATION.md').write_text('\n'.join(lines)+'\n')


def evaluate(args):
    registration=check_registration();prediction_binding(args);defs=json.loads((HERE/'definitions.json').read_text())
    out=args.output.resolve();out.mkdir(exist_ok=False,parents=True)
    inputs=[args.predictions,args.predictions.with_name('calibration.json'),args.prediction_seal,NATIVE,TRACE,OLDSEAL,registration]
    save(out/'registered_before_arrays.json',dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),
        source_sha256=source_map(),input_bindings={str(p.resolve().relative_to(ROOT)):binding(p) for p in inputs},
        note='Closed predictions and native target arrays opened only after this source/input receipt.'))
    p=read_npz(args.predictions);native=read_npz(NATIVE);i,j,guards=integrity(p,native,defs)
    calibration=json.loads(args.predictions.with_name('calibration.json').read_text())
    signals=None;primary=None;windows={};empty_holds=[]
    if all(guards.values()):
        signals=derive(p,native['exact_qpos'][j],native['exact_qvel'][j],native['exact_reference_quat'][j],defs['control_dt_s'])
        primary=summarize(signals,defs)
        for name,(lo,hi) in defs['windows_by_command_start_s'].items():
            mask=(p['time_s']>=lo-1e-9)&(p['time_s']<hi-1e-9);windows[name]=summarize(signals,defs,mask)
        trace=read_npz(TRACE);counts=np.diff(trace['contact_offsets'])
        for start,end in zip(p['time_s'],p['end_time_s']):
            ids=np.flatnonzero((trace['time_s']>start+1e-9)&(trace['time_s']<=end+1e-9))
            if np.any(counts[ids]==0):empty_holds.append(float(start))
        np.savez_compressed(out/'signals.npz',**signals)
    all_gates={**{'integrity_'+k:v for k,v in guards.items()},**({} if primary is None else primary['gates'])}
    passed=all(guards.values()) and primary is not None and primary['adequacy_passed']
    report=dict(iteration='I-90',scope=defs['scope'],definitions=defs,decision='PASS_LOCAL_MODEL_SCREEN' if passed else 'STOP_LOCAL_MODEL_INADEQUATE',
        integrity_gates=guards,primary=primary,descriptive_windows=windows,all_gates=all_gates,
        passed_gate_count=sum(all_gates.values()),total_gate_count=len(all_gates),
        command_starts_with_empty_raw_contact_solve_s=empty_holds,calibration_diagnostic=calibration,
        no_samples_excluded=True,no_new_Gazebo_run=True,no_gain_design_or_controller_change=True,
        limitation=defs['causal_limit'])
    save(out/'report.json',report);plot(out,signals,report);interpret(out,report);check_registration()
    save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(clean(dict(decision=report['decision'],gates=all_gates,primary=primary,output=out)),indent=2))


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register-only',action='store_true')
    ap.add_argument('--predictions',type=Path);ap.add_argument('--prediction-seal',type=Path);ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    if args.register_only:register();return
    if any(getattr(args,k) is None for k in ['predictions','prediction_seal','output']):ap.error('Predictions, closedseal andoutput required')
    evaluate(args)


if __name__=='__main__':main()
