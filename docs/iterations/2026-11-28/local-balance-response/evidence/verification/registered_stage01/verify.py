"""Independent I90 prediction metrics; no plant, controller or integration calls."""
from pathlib import Path
from datetime import datetime,timezone
import argparse
import hashlib
import json
import shutil
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
HERE=Path(__file__).resolve().parent
NATIVE=ROOT/'results/holding_feedforward_probe_20261128/campaign/runs/N/child/campaign/runs/eight_m100_N/precision.npz'
OLD_SEAL=ROOT/'results/holding_feedforward_probe_20261128/campaign/outputs_sealed.json'
OLD_BASE=ROOT/'results/holding_feedforward_probe_20261128'


def binding(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    return v


def save(path,v):
    with Path(path).open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def arrays(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def rotations(qpos):
    q=np.asarray(qpos,float)[:,3:7].copy()
    assert np.max(abs(np.linalg.norm(q,axis=1)-1))<=1e-6
    q/=np.linalg.norm(q,axis=1)[:,None]
    w,x,y,z=q.T
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]).transpose(2,0,1)


def world_rates(qpos,qvel):return np.einsum('nij,nj->ni',rotations(qpos),np.asarray(qvel)[:,3:6])


def norm_stats(v):
    n=np.linalg.norm(np.asarray(v,float),axis=1)
    return dict(rms=float(np.sqrt(np.mean(n*n))),maximum=float(n.max()))


def scalar_stats(v):
    v=np.asarray(v,float)
    return dict(rms=float(np.sqrt(np.mean(v*v))),maximum=float(abs(v).max()))


def group_scores(actual,predicted,rules,improvement):
    actual=np.asarray(actual,float);predicted=np.asarray(predicted,float)
    assert actual.shape==predicted.shape and actual.ndim==2 and actual.shape[1]==3
    a=norm_stats(actual);e=norm_stats(predicted-actual)
    rms_limit=max(rules['informative_floor'],rules['rms_relative']*a['rms'])
    max_limit=max(rules['max_floor'],rules['max_relative']*a['maximum'])
    benefit_limit=(1-improvement)*a['rms']
    checks=dict(informative=a['rms']>=rules['informative_floor'],
        rms_error=e['rms']<=rms_limit,max_error=e['maximum']<=max_limit,
        rms_improvement=e['rms']<=benefit_limit)
    return dict(actual_increment=a,increment_error=e,constant_velocity_baseline_error=a,
        rms_error_limit=rms_limit,max_error_limit=max_limit,improvement_error_limit=benefit_limit,
        fractional_rms_improvement=None if a['rms']==0 else 1-e['rms']/a['rms'],
        checks=checks,passed=all(checks.values()))


def compute(predicted,target_qpos,target_qvel,definitions):
    q0,v0=predicted['start_qpos'],predicted['start_qvel'];qp,vp=predicted['predicted_qpos'],predicted['predicted_qvel']
    for x,shape in [(q0,(46,10)),(v0,(46,9)),(qp,(46,10)),(vp,(46,9)),(target_qpos,(46,10)),(target_qvel,(46,9))]:
        assert x.shape==shape and np.isfinite(x).all()
    av=np.asarray(target_qvel)[:,:3]-v0[:,:3];pv=vp[:,:3]-v0[:,:3]
    aomega=world_rates(target_qpos,target_qvel)-world_rates(q0,v0)
    pomega=world_rates(qp,vp)-world_rates(q0,v0)
    dot=np.einsum('ni,ni->n',rotations(qp)[:,:,2],rotations(target_qpos)[:,:,2])
    # atan2 avoids losing tiny resolved endpoint rotations to arccos rounding.
    cross=np.cross(rotations(qp)[:,:,2],rotations(target_qpos)[:,:,2])
    up=np.degrees(np.arctan2(np.linalg.norm(cross,axis=1),np.clip(dot,-1,1)))
    translation=group_scores(av,pv,definitions['translation'],definitions['minimum_rms_improvement'])
    angular=group_scores(aomega,pomega,definitions['world_angular'],definitions['minimum_rms_improvement'])
    up_stats=scalar_stats(up)
    up_checks=dict(rms=up_stats['rms']<=definitions['up_endpoint_rms_deg'],maximum=up_stats['maximum']<=definitions['up_endpoint_max_deg'])
    permitted=translation['passed'] and angular['passed'] and all(up_checks.values())
    return dict(translation=translation,world_angular=angular,up_endpoint_deg=up_stats,up_checks=up_checks,
        all_primary_gates_pass=bool(permitted),decision='PERMIT_CONDITIONAL_GAIN_STUDY' if permitted else 'STOP_MODEL_NOT_CREDIBLE_FOR_GAIN_STUDY'),dict(
        actual_translation_increment=av,predicted_translation_increment=pv,actual_world_angular_increment=aomega,
        predicted_world_angular_increment=pomega,up_endpoint_error_deg=up)



def feedback_error(qpos,qvel,xy,raw_quat,nominal_joints,reference_qvel,normal,radius):
    """Reconstruct declared native error map, using quaternion algebra only."""
    qpos=np.asarray(qpos,float);qvel=np.asarray(qvel,float)
    w,x,y,z=qpos[3:7]
    yaw=float(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    c,s=np.cos(yaw),np.sin(yaw);heading=np.array([[c,s],[-s,c]])
    target_quat=np.empty(4)
    mujoco.mju_mulQuat(target_quat,np.asarray(raw_quat,float),np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)]))
    dq=np.zeros(9);dq[:2]=qpos[:2]-np.asarray(xy,float)
    mujoco.mju_subQuat(dq[3:6],qpos[3:7],target_quat)
    dq[6:9]=qpos[7:10]-np.asarray(nominal_joints,float)
    vref=np.asarray(reference_qvel,float).copy();vref[2]=-float(np.asarray(normal)[:2]@vref[:2])/max(normal[2],.2)
    error=np.r_[dq,qvel-vref];error[:2]=heading@error[:2];error[9:11]=heading@error[9:11]
    error[6:9]=(error[6:9]+np.pi)%(2*np.pi)-np.pi
    error[7:9]=0.;error[6]=error[0]/radius-error[4]
    return error,vref


def feedback_audit(native,ids):
    errors=[];velocity_references=[]
    for i in ids:
        e,v=feedback_error(native['exact_qpos'][i],native['exact_qvel'][i],native['exact_reference_xy'][i],
            native['exact_reference_quat'][i],native['exact_nominal_joints_before'][i],
            native['exact_reference_qvel'][i],native['exact_estimated_normal'][i],.12)
        errors.append(e);velocity_references.append(v)
    errors=np.asarray(errors);velocity_references=np.asarray(velocity_references)
    lqr=-np.einsum('nij,nj->ni',native['exact_feedback_gain'][ids],errors)
    maximum=dict(error=float(np.max(abs(errors-native['exact_error'][ids]))),
        feedback_reference_qvel=float(np.max(abs(velocity_references-native['exact_feedback_reference_qvel'][ids]))),
        lqr=float(np.max(abs(lqr-native['exact_lqr_command'][ids]))))
    assert max(maximum.values())<=1e-10,maximum
    return dict(rows=len(ids),max_absolute_reconstruction_errors=maximum,
        declared_pipeline='Raw native quaternion times current yaw; currentZ; tangentVz; quaternion difference; headingXY; cyclic wrap/zero; derived rolling shaft error. Heading helper disabled. K is recorded, not recomputed.',
        no_live_observer_controller_or_dynamics_call=True,not_an_A_minus_BK_stability_certificate=True)


def source_map():
    paths=[HERE/'verify.py',HERE/'test_verify.py',HERE/'definitions.json',ROOT/'src/spherical_wheel/offroad_control.py',ROOT/'src/spherical_wheel/sim.py']
    return {str(p.relative_to(ROOT)):binding(p)['sha256'] for p in paths}


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    for name in ['verify.py','test_verify.py','definitions.json']:shutil.copy2(HERE/name,out/name)
    save(out/'registration.json',dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),
        source_sha256=source_map(),target_arrays_opened=False,prediction_arrays_opened=False,
        definitions=json.loads((HERE/'definitions.json').read_text())))
    print(json.dumps(dict(registration=str((out/'registration.json').relative_to(ROOT)),sha256=binding(out/'registration.json')['sha256'])))


def check_registration():
    p=HERE/'registered_stage01/registration.json';r=json.loads(p.read_text());assert r['source_sha256']==source_map();return p


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register-only',action='store_true')
    ap.add_argument('--predictions',type=Path);ap.add_argument('--root-seal',type=Path);ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    if args.register_only:register();return
    if any(getattr(args,k) is None for k in ['predictions','root_seal','output']):ap.error('Require predictions, root-seal and output')
    own=check_registration();definitions=json.loads((HERE/'definitions.json').read_text());seal=json.loads(args.root_seal.read_text())
    sealed_base=ROOT/seal['relative_base']
    expected=seal['files'][str(args.predictions.resolve().relative_to(sealed_base))]
    assert binding(args.predictions)==expected
    old=json.loads(OLD_SEAL.read_text());assert binding(NATIVE)==old['files'][str(NATIVE.relative_to(OLD_BASE))]
    out=args.output;out.mkdir(exist_ok=False)
    save(out/'registered_before_arrays.json',dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),
        own_registration=binding(own),source_sha256=source_map(),input_bindings={str(p.resolve().relative_to(ROOT)):binding(p) for p in [NATIVE,args.predictions,args.root_seal]},
        no_new_physics=True,no_controller_or_dynamics_import=True))
    p=arrays(args.predictions);native=arrays(NATIVE)
    ticks=np.rint(native['time_s']/.005).astype(int);wanted=np.arange(21104,21150)
    ids=np.array([np.flatnonzero(ticks==k).item() for k in wanted])
    assert len(ids)==definitions['holds'] and np.array_equal(p['source_index'],ids)
    np.testing.assert_allclose(p['time_s'],105.52+.005*np.arange(46),atol=1e-8,rtol=0)
    np.testing.assert_allclose(p['end_time_s'],p['time_s']+.005,atol=1e-8,rtol=0)
    for actual,key in [('start_qpos','exact_qpos'),('start_qvel','exact_qvel'),('previous_applied','exact_previous_applied'),('held_command','exact_applied')]:
        assert p[actual].dtype==native[key][ids].dtype and p[actual].tobytes()==native[key][ids].tobytes(),actual
    feedback=feedback_audit(native,ids)
    metrics,signals=compute(p,native['exact_qpos'][ids+1],native['exact_qvel'][ids+1],definitions)
    save(out/'report.json',dict(iteration='I-90',scope='Independent saved-state one-step model audit; no new physics, controller/gain change or stability certification.',
        rows=len(ids),first_start_s=float(p['time_s'][0]),last_end_s=float(p['end_time_s'][-1]),
        exact_saved_start_and_command_alignment=True,feedback_error_reconstruction=feedback,metrics=metrics,definitions=definitions,
        limitations='Local 5ms state-reset prediction only. Targets/truecontacts are evaluation-only. All anchors retained. Engineering floors, not hardware calibration.'))
    np.savez_compressed(out/'signals.npz',time_s=p['time_s'],**signals)
    check_registration();save(out/'artifact_manifest.json',dict(files={f.name:binding(f) for f in out.iterdir() if f.is_file()}))
    print(json.dumps(clean(metrics),indent=2))


if __name__=='__main__':main()
