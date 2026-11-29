"""Independent I94 native-only force spotcheck; no dynamics or benefit scoring."""
from pathlib import Path
from datetime import datetime,timezone
import json
import numpy as np
import verify

ROOT=verify.ROOT
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
RAW=BASE/'campaign/native45_stage01/substeps.npz'
PRIMARY=BASE/'analysis/native_force_context_stage01/report.json'
NAMES=['shell_A','shell_B','belt_A','belt_B','body']
MAP=np.array([0,1,2,3,0,1,4])


def main():
    out=HERE/'native_force_spotcheck_stage01';out.mkdir(exist_ok=False)
    verify.save(out/'registered_before_arrays.json',dict(iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),
        source={str(p.relative_to(ROOT)):verify.binding(p) for p in [Path(__file__).resolve(),HERE/'verify.py']},
        inputs={str(p.relative_to(ROOT)):verify.binding(p) for p in [RAW,PRIMARY]},
        scope='Independent verification of already reported native35.4s force groups and fixed30–38s admitted-family counts. Native outcome known; candidate outcome not opened. No new benefit threshold.',
        force_rule='Retain ALL admitted signed world force vectors. Pressure=max(n dot f,0); tangent=f-(n dot f)n. Zero-normal tangent diagnostic uses abs(n dot f)<=1e-8 and |tangent|>1e-8.'))
    z=verify.arrays(RAW);rows=z['contact_rows'];names=list(z['contact_fields'])
    indices={name:names.index(name) for name in ['tag','nx','ny','nz','fx','fy','fz','admitted']}
    normals=rows[:,[indices[x] for x in ['nx','ny','nz']]]
    forces=rows[:,[indices[x] for x in ['fx','fy','fz']]]
    pressure_signed=np.sum(normals*forces,axis=1)
    tangent=forces-normals*pressure_signed[:,None]
    family=MAP[rows[:,indices['tag']].astype(int)];admitted=rows[:,indices['admitted']]>=.5
    ghost=(abs(pressure_signed)<=1e-8)&(np.linalg.norm(tangent,axis=1)>1e-8)
    j=int(np.argmin(abs(z['time_s']-35.4)));assert abs(z['time_s'][j]-35.4)<1e-8
    keep=np.zeros(len(rows),bool);keep[z['contact_offsets'][j]:z['contact_offsets'][j+1]]=True;keep&=admitted
    groups={}
    for k,name in enumerate(NAMES):
        m=keep&(family==k)
        groups[name]=dict(admitted_rows=int(m.sum()),pressure_sum_N=float(np.maximum(pressure_signed[m],0.).sum()),force_world_N=forces[m].sum(axis=0).tolist(),normal_vectors=normals[m].tolist(),zero_pressure_nonzero_tangent_rows=int(np.sum(m&ghost)))
    row_time=np.repeat(z['time_s'],np.diff(z['contact_offsets']))
    window=(row_time>=30.-1e-8)&(row_time<=38.+1e-8)&admitted
    totals={name:dict(admitted_rows=int(np.sum(window&(family==k))),zero_pressure_tangent_rows=int(np.sum(window&(family==k)&ghost))) for k,name in enumerate(NAMES)}
    primary=json.loads(PRIMARY.read_text());frame=min(primary['snapshots'],key=lambda x:abs(x['time_s']-35.4));assert abs(frame['time_s']-35.4)<1e-8
    max_error=0.
    for name,group in groups.items():
        other=frame['groups'][name]
        assert group['admitted_rows']==other['admitted_rows'] and group['zero_pressure_nonzero_tangent_rows']==other['zero_pressure_nonzero_tangent_rows']
        error=max(abs(group['pressure_sum_N']-other['pressure_sum_N']),float(np.max(abs(np.asarray(group['force_world_N'])-other['force_world_N']))))
        max_error=max(max_error,error);assert error<1e-10
        assert totals[name]['admitted_rows']==primary['all_admitted_rows_30_to_38s'][name]['admitted_rows']
        assert totals[name]['zero_pressure_tangent_rows']==primary['all_admitted_rows_30_to_38s'][name]['zero_pressure_tangent_rows']
    verify.save(out/'report.json',dict(iteration='I-94',frame_s=float(z['time_s'][j]),groups=groups,fixed30_to38=totals,primary_agrees=True,max_force_or_pressure_error_N=max_error,
        caveat='Last-solve exported force samples, not exact impulses. The fixed30–38s absence of belt/body/zero-normal-tangent rows does not establish absence during the whole stall or its entry. Primary28.115s snapshot separately includes zero-normal tangent rows. Not a controller benefit result.'))
    verify.save(out/'artifact_manifest.json',dict(files={p.name:verify.binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(dict(output=str(out),primary_agrees=True,max_error_N=max_error,fixed30_to38=totals)))


if __name__=='__main__':main()
