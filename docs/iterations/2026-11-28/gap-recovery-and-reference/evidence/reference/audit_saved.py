"""I95 saved-state headroom action audit; no controller/simulation replay."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import numpy as np
from spherical_wheel.reference_effort import ReferenceEffortLimiter

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/baseline_trajectory_suite_20261128'
CASES=[f'{route}_{phase}_N' for route in ['straight','eight'] for phase in ['m100','p030','p090']]


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(v):
    if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return v.item()
    return v
def write(p,v):
    with p.open('x') as f:json.dump(clean(v),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def main():
    out=HERE/'saved_action_stage01';out.mkdir(exist_ok=False)
    sealpath=OLD/'campaign/outputs_sealed.json';seal=json.loads(sealpath.read_text());paths={}
    for case in CASES:
        p=OLD/'campaign/runs'/case/'child/campaign/runs'/case/'precision.npz'
        assert binding(p)==seal['files'][str(p.relative_to(OLD))];paths[case]=p
    sources=[Path(__file__),ROOT/'src/spherical_wheel/reference_effort.py',HERE/'adapter.py']
    write(out/'registered_before_arrays.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        sources={str(p.relative_to(ROOT)):binding(p) for p in sources},
        inputs={str(p.relative_to(ROOT)):binding(p) for p in [sealpath,*paths.values()]},
        method='Current exactK/recordedstate pre-sync affine projection, sequentialalphahistoryonunchangednative states. Finalshadowusesrecordedsyncweights/fade andnativeairbornedamping. No plantstepornewcontrollerhistory. Settingsfixedbeforethese arrays.',
        limitation='Action/instantaneouscommand feasibility only; changedcommandwouldchangemotion/observer/contacthistory. Nottrajectoryimprovement.'))
    reports={};signals={}
    for case,path in paths.items():
        with np.load(path,allow_pickle=False) as z:
            keys=['time_s','exact_feedback_reference_qvel','exact_feedback_gain','exact_equilibrium_command','exact_rolling_feedforward',
                'exact_support_command','exact_lqr_command','exact_requested','exact_input_bounds','exact_sync_weights','exact_drive_fade']
            p={k:z[k] for k in keys}
        t=p['time_s'];n=len(t);raw=p['exact_feedback_reference_qvel'][:,6:9];B=p['exact_feedback_gain'][:,:,15:18]
        native=p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+p['exact_lqr_command']
        lim=ReferenceEffortLimiter();used=[];alpha=[];feasible=[];baseok=[];overrides=[];samples=[]
        for i in range(n):
            r,d=lim.update(raw[i],B[i],native[i],p['exact_input_bounds'][i],t[i],.005)
            used.append(r);alpha.append(d['scale']);feasible.append(d['feasible_scalar_exists']);baseok.append(d['base_alone_feasible']);overrides.append(d['recovery_rate_override'])
            if abs(t[i]-20.585)<1e-8 or abs(t[i]-18.940)<1e-8 or abs(t[i]-103.4)<1e-8:
                samples.append(dict(time_s=t[i],diagnostics=d))
        used=np.asarray(used);alpha=np.asarray(alpha);feasible=np.asarray(feasible);baseok=np.asarray(baseok)
        delta=np.einsum('nij,nj->ni',B,used-raw);sync=(1-p['exact_sync_weights'])*delta
        final=p['exact_requested']+sync
        f=p['exact_drive_fade'][:,None]
        final[:,:3]+=(f-1)*sync[:,:3]+(1-f)*.01*(used-raw)
        caps=p['exact_input_bounds'];before=np.any(abs(p['exact_requested'])>caps+1e-12,axis=1);after=np.any(abs(final)>caps+1e-12,axis=1)
        mod=np.any(used!=raw,axis=1)
        reports[case]=dict(rows=n,modified_rows=int(mod.sum()),first_modified_s=float(t[np.flatnonzero(mod)[0]]) if mod.any() else None,
            no_feasible_scalar_rows=int((~feasible).sum()),base_alone_infeasible_rows=int((~baseok).sum()),recovery_floor_override_rows=int(np.sum(overrides)),
            raw_joint_reference_abs_max_rad_s=float(abs(raw).max()),used_joint_reference_abs_max_rad_s=float(abs(used).max()),
            recorded_final_clipped_rows=int(before[:-1].sum()),shadow_final_clipped_rows=int(after[:-1].sum()),
            newly_clipped_shadow_rows=int(np.sum(after[:-1]&~before[:-1])),corrected_shadow_clip_rows=int(np.sum(before[:-1]&~after[:-1])),
            samples=samples,limitation='Shadowstateactions, notnewtrajectoryresults; scalarfallbackpreservesnativewhenbalance/headroomcannotberepairedbythisreferencefamily.')
        signals.update({case+'__'+key:value for key,value in dict(time_s=t,native_reference=raw,used_reference=used,scale=alpha,shadow_final_requested=final,feasible=feasible).items()})
    write(out/'report.json',dict(iteration='I-95',cases=reports))
    np.savez_compressed(out/'signals.npz',**signals)
    write(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps({k:{key:value for key,value in v.items() if key not in ['samples','limitation']} for k,v in reports.items()}))


if __name__=='__main__':main()
