"""Independent I103 full used/raw scoring and goal-release recurrence.
No primary/controller/policy code is imported. Exact H/G math audit is reused
from the prior independent verifier; J recurrence is reconstructed here.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
PRIOR=ROOT/'results/gap_coordinated_recovery_20261129/verification/verify.py'
spec=importlib.util.spec_from_file_location('i103_independent_prior',PRIOR);z=importlib.util.module_from_spec(spec);spec.loader.exec_module(z);v=z.v
OLD=ROOT/'results/gap_coordinated_recovery_20261129';DEFS=BASE/'evaluation/definitions.json'
binding=z.binding;save=z.save


def quintic(x):return x*x*x*(10.+x*(-15.+6.*x))
def release_schedule(i,activation,stop_entry,release,completed,mode,velocity,acceleration,Gmode):
    eligible=activation is not None and Gmode!='shift' and np.linalg.norm(velocity)<=.005 and np.linalg.norm(acceleration)<=1e-12
    if mode=='moving':
        stop_entry=(i if stop_entry is None else stop_entry) if eligible else None
        if stop_entry is not None and i-stop_entry>=50:mode='release';release=i
    tau=.2
    if mode=='release':
        if i-release>=100:mode='native_goal';completed=i;tau=0.
        else:tau=.2*(1.-quintic((i-release)*.005/.5))
    elif mode=='native_goal':tau=0.
    return stop_entry,release,completed,mode,tau,eligible


def streamJ(path,p,constants):
    rawq=np.zeros((len(p['time_s']),4));R=v.rotations(p['exact_qpos'][:,3:7]);active=False;activation=None;control=None;heldloads=None
    stop_entry=release=completed=None;mode='moving';maxnormal=maxsupport=0.;counts={};firstrelease=None;rows=0
    for i,line in enumerate(path.open()):
        row=json.loads(line);rows+=1;d=row['feature'];f=d['normal_conditioner'];g=d['goal_release'];raw=p['exact_estimated_normal'][i]
        assert row['variant']=='J' and row['candidate_declared_boundary_verified'] and abs(row['time_s']-p['time_s'][i])<1e-8
        rawq[i]=row['raw_native_reference_quat'];np.testing.assert_array_equal(raw,d['raw_normal']);assert row['estimator']['native_hold_axis']==row['estimator']['passed_hold_axis']
        np.testing.assert_array_equal(g['planned_velocity'],row['requested_velocity']);np.testing.assert_array_equal(g['planned_acceleration'],p['exact_reference_acceleration_m_s2'][i])
        stop_entry,release,completed,mode,tau,eligible=release_schedule(i,activation,stop_entry,release,completed,mode,np.asarray(g['planned_velocity']),np.asarray(g['planned_acceleration']),d['mode'])
        initializing=not active and d['mode']=='shift' and mode!='native_goal'
        if initializing:active=True;activation=i
        if mode=='native_goal':active=False
        expected=raw.copy() if not active or initializing else control+.005/(tau+.005)*(raw-control)
        if active and not initializing:expected/=np.linalg.norm(expected)
        maxnormal=max(maxnormal,float(np.max(abs(expected-np.asarray(d['control_normal'])))))
        np.testing.assert_allclose(d['control_normal'],expected,atol=1e-14,rtol=0)
        assert g['mode']==mode and g['stop_entry_control_index']==stop_entry and g['release_start_control_index']==release and g['release_completed_control_index']==completed
        assert g['eligible_stop_intent']==eligible and g['effective_time_constant_s']==tau
        assert f['active']==active and f['blend']==(.005/(tau+.005) if active and not initializing else 0.)
        if completed is not None:assert g['internal_reset_count']==1 and g['permanently_raw_until_reset'];np.testing.assert_array_equal(d['control_normal'],raw)
        if mode=='release' and firstrelease is None:firstrelease=i
        counts[mode]=counts.get(mode,0)+1;control=np.asarray(d['control_normal']).copy()
        assert d['original_feedback_calls']==d['original_support_consumer_calls']==d['original_reference_construction_calls']==1 and d['observer_or_preview_calls_added']==0
        assert d['estimator_normal_unchanged'] and d['rolling_feedforward_unchanged']
        np.testing.assert_array_equal(d['native_vref'],p['exact_reference_qvel'][i]);np.testing.assert_array_equal(d['feedback_reference_qvel'],p['exact_feedback_reference_qvel'][i])
        np.testing.assert_array_equal(d['used_gain'],p['exact_feedback_gain'][i]);np.testing.assert_array_equal(d['used_error'],p['exact_error'][i])
        np.testing.assert_array_equal(d['native_rolling_feedforward'],p['exact_rolling_feedforward'][i]);np.testing.assert_array_equal(d['native_reference_quat'],rawq[i])
        np.testing.assert_allclose(p['exact_feedback_reference_qvel'][i,2],-raw[:2]@p['exact_reference_qvel'][i,:2]/max(raw[2],.2),atol=1e-12,rtol=0)
        loads=p['exact_estimated_support_loads_N'][i]
        if sum(loads)>.001:heldloads=loads.copy()
        usedloads=loads if heldloads is None else heldloads
        np.testing.assert_allclose([d['support_loads_N'][name] for name in ['shell_A','shell_B','belt_A','belt_B']],usedloads,atol=1e-12,rtol=0)
        rawsupport=z.support(raw,usedloads,R[i],p['exact_qpos'][i,7],constants);usedsupport=z.support(control,usedloads,R[i],p['exact_qpos'][i,7],constants)
        maxsupport=max(maxsupport,float(np.max(abs(usedsupport-p['exact_support_command'][i]))));np.testing.assert_allclose(usedsupport,p['exact_support_command'][i],atol=1e-11,rtol=0)
        np.testing.assert_allclose(rawsupport,d['raw_native_support_command'],atol=1e-11,rtol=0)
        a=p['exact_reference_acceleration_m_s2'][i];qr=z.tilt(raw,a,constants);qc=z.tilt(control,a,constants)
        base=z.multiply(z.multiply(rawq[i],np.r_[qr[0],-qr[1:]]),qc)
        np.testing.assert_allclose(z.lean_compose(base,np.asarray(d['delivered_offset_rad'])),p['exact_reference_quat'][i],atol=1e-11,rtol=0)
        np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
    assert rows==len(rawq)
    return rawq,dict(rows=rows,scope_passed=True,activation_s=None if activation is None else activation*.005,first_release_s=None if firstrelease is None else firstrelease*.005,completed_release_s=None if completed is None else completed*.005,mode_rows=counts,filter_formula_max_abs=maxnormal,support_formula_max_abs=maxsupport)


def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    files=[Path(__file__),HERE/'test_contracts.py',PRIOR,z.PRIOR,z.w.OLDMATH,z.w.ROUTE,DEFS,z.I91DEFS,BASE/'feature/frozen_stage01/receipt.json',OLD/'verification/registered_stage01/registration.json']
    save(out/'registration.json',dict(iteration='I-103',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},constants=json.loads((OLD/'verification/registered_stage01/registration.json').read_text())['constants'],definitions=json.loads(DEFS.read_text()),new_J_arrays_opened=False,scope='Direct full12 performance gates under actual used and raw-current-native targets, six windows, all79 H/J preeffect and physical boundary, direct J release/filter/support/quaternion ledger, prefix held-mask copy; recovery-schema metadata outside scoring scope.'))
    for p in files:
        target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)


def run(a):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    for name,b in reg['sources'].items():assert binding(ROOT/name)==b,name
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    outers=dict(N=OLD/'campaign/eight_p090_N',H=OLD/'campaign/eight_p090_H',J=a.candidate.resolve());paths={arm:{'precision':o/'child/campaign/runs/eight_p090_N/precision.npz','features':o/'feature_rows.jsonl','summary':o/'child/campaign/runs/eight_p090_N/summary.json','outcome':o/'outcome.json'} for arm,o in outers.items()}
    save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for group in paths.values() for p in group.values()}))
    data={k:v.load(g['precision']) for k,g in paths.items()};spec=importlib.util.spec_from_file_location('i103_independent_route',z.w.ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('eight');line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
    fullused={};fullraw={};windows={};audits={};prefix={};d91=json.loads(z.I91DEFS.read_text())
    for arm,p in data.items():
        rawq,audit=streamJ(paths[arm]['features'],p,reg['constants']) if arm=='J' else z.stream(paths[arm]['features'],p,reg['constants']);audits[arm]=audit
        series=v.series(p,[dict(raw_native_reference_quat=q) for q in rawq],line,data['N']);summary=json.loads(paths[arm]['summary'].read_text())
        fullused[arm]=z.strict(p,series,summary,d91);fullraw[arm]=z.strict(p,series,summary,d91,True);windows[arm]={}
        for name,(lo,hi) in reg['definitions']['windows'].items():
            mask=v.mask(p['time_s'],lo,hi);windows[arm][name]={}
            for key in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2']:
                chosen=mask.copy()
                if key.startswith('acceleration'):chosen[:10]=False;chosen[10:] &= mask[:-10]
                windows[arm][name][key]=v.stats(p['time_s'],series[key],chosen)
        held=p['command_held_after_row'].copy();px=z.prefix(p);assert not px['command_held_after_row'][-1] and np.array_equal(p['command_held_after_row'],held)
        closure=sum(p[k] for k in z.COMPONENTS)-p['exact_applied'];assert np.max(abs(closure))<1e-11
        assert v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds'])) and v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
    H,J=data['H'],data['J'];diff={k:v.firstdiff(H[k],J[k]) for k in H};effect=min([diff[k] for k in ['exact_requested','exact_applied','exact_reference_quat','exact_support_command'] if diff[k] is not None],default=None);actual=diff['exact_applied']
    if effect is not None:
        for k in H:assert v.exact(H[k][:effect],J[k][:effect]),k
    if actual is not None:
        for k in v.PHYSICAL:assert v.exact(H[k][:actual+1],J[k][:actual+1]),k
    assert len(diff)==79
    first={k:None if x is None else float(H['time_s'][x]) for k,x in diff.items()}
    report=dict(iteration='I-103',full_route_used=fullused,full_route_raw_current_native=fullraw,windows=windows,feature_audits=audits,H_J_first_difference_s=first,all79_pre_effect_exact=True,physical_through_first_applied_exact=True,raw_held_masks_preserved=True,prefix45_terminal_mask_copy_only=True,no_automatic_adoption=True,decision='GOAL_POLICY_REQUIRES_ROOT_REVIEW' if fullused['J']['performance_passed'] and fullraw['J']['performance_passed'] else 'FULL_ROUTE_LIMITATIONS_REMAIN')
    save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(v.clean(dict(decision=report['decision'],J_used=fullused['J']['performance_passed'],J_raw=fullraw['J']['performance_passed'],audit=audits['J']))))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if a.register:register()
    else:run(a)
