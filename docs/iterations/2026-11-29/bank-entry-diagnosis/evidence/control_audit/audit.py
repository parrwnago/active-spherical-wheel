"""I110 frozen-input normal/control diagnosis. Kinematics only, no physics."""
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import argparse
import hashlib
import importlib.util
import json
import shutil
import traceback
import zipfile
import numpy as np

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
BASE=ROOT/'results/simple_terrain_handoff_20261129'
SCOPE=HERE.parent/'protocol/scope.json'


def module(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m


math=module(HERE/'arithmetic.py','i110_control_arithmetic')


def bind(p):
    return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v


def save(p,v):
    p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(clean(v),indent=2,sort_keys=True,allow_nan=False)+'\n')


def register():
    out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False)
    scope=json.loads(SCOPE.read_text());inputs=dict(scope['bound_inputs']);inputs[str(SCOPE.relative_to(ROOT))]=bind(SCOPE)
    protocol=BASE/'protocol/frozen_stage01/protocol.json';inputs[str(protocol.relative_to(ROOT))]=bind(protocol)
    executed=json.loads(protocol.read_text())
    for case in scope['cases']:
        for p in (BASE/'campaign'/case/'workspace/mirror').rglob('*'):
            if p.is_file():inputs[str(p.relative_to(ROOT))]=bind(p)
    sources={}
    for p in [*HERE.glob('*.py'),HERE/'definitions.json',*sorted((ROOT/'src/spherical_wheel').rglob('*.py'))]:
        relative=str(p.relative_to(ROOT));sources[relative]=bind(p)
        if relative in executed['source_sha256'] and sources[relative]['sha256']!=executed['source_sha256'][relative]:
            raise AssertionError('Executed I109 source changed: '+relative)
        dst=out/'source'/relative;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
    for name,expected in inputs.items():assert bind(ROOT/name)==expected,name
    schemas={}
    for case in scope['cases']:
        p=BASE/'campaign'/case/'precision.npz'
        with zipfile.ZipFile(p) as z:
            fields={}
            for entry in z.infolist():
                with z.open(entry) as f:
                    version=np.lib.format.read_magic(f)
                    reader=np.lib.format.read_array_header_1_0 if version==(1,0) else np.lib.format.read_array_header_2_0
                    shape,fortran,dtype=reader(f)
                fields[entry.filename[:-4]]=dict(shape=shape,dtype=str(dtype),fortran=fortran)
            schemas[case]=fields
    save(out/'schema_headers_only.json',schemas)
    save(out/'registration.json',dict(iteration='I-110 control audit',scope='Posthoc known outcomes, before own numeric-array reductions. NPZ headers only inspected.',source=sources,inputs=inputs))
    print(json.dumps(dict(registration=str(out/'registration.json'),source_count=len(sources),input_count=len(inputs),arrays_reduced=False)))


def load(p):
    with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def normalize_rows(v):
    lengths=np.linalg.norm(v,axis=1);return np.divide(v,lengths[:,None],out=np.full_like(v,np.nan),where=lengths[:,None]>1e-15)


def recorded_normals(p,f,radius):
    n=len(p['time_s']);facet=np.full((n,3),np.nan);intrinsic=np.full((n,3),np.nan);measurement=np.full((n,3),np.nan);pressure=np.zeros(n)
    for i in range(1,n):
        j=5*i-1
        if abs(f['time_s'][j]-p['time_s'][i])>1e-8:raise AssertionError('Last-solve control clocks differ')
        rows=f['contact_rows'][f['contact_offsets'][j]:f['contact_offsets'][j+1]]
        rows=rows[(rows[:,12]>=.5)&(rows[:,0]<6)]
        if not len(rows):continue
        force=rows[:,7:10];normals=rows[:,4:7];fn=np.maximum(0.,np.sum(force*normals,axis=1));pressure[i]=np.sum(fn)
        if pressure[i]>1e-9:facet[i]=math.unit(np.sum(fn[:,None]*normals,axis=0))
        moment=np.sum(np.cross(rows[:,1:4]-p['exact_qpos'][i,:3],force),axis=0)
        intrinsic[i]=math.intrinsic(np.sum(force,axis=0),moment,radius)
        admissible=(rows[:,10]>0.)|(np.sum(force*normals,axis=1)>0.)
        rr=rows[admissible];ff=force[admissible]
        if len(rr):measurement[i]=math.intrinsic(np.sum(ff,axis=0),np.sum(np.cross(rr[:,1:4]-p['exact_qpos'][i,:3],ff),axis=0),radius)
    return facet,intrinsic,measurement,pressure


def forbidden(*args,**kwargs):raise AssertionError('Physics/dynamics/contact-solver call forbidden in I110 control audit')


def reduce_case(case,definitions):
    import mujoco
    from spherical_wheel.contact_sensing import SupportLocator
    from spherical_wheel.experiments import _rolling_allocation
    directory=BASE/'campaign'/case;p=load(directory/'precision.npz');f=load(directory/'substeps.npz');t=p['time_s'];count=len(t)
    model=mujoco.MjModel.from_xml_path(str(directory/'workspace/mirror/model_offroad.xml'));data=mujoco.MjData(model)
    config=json.loads((directory/'workspace/mirror/model_config.json').read_text());radius=float(config['geometry']['sphere_radius_m']);gap=float(config['geometry']['equatorial_gap_half_m'])
    fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork');carrier=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'carrier')
    gravity=abs(float(config['simulation']['gravity_m_s2'][2]));total_mass=float(model.body_subtreemass[fork]);weight=total_mass*gravity
    lean_factor=total_mass*radius/float(model.body_mass[fork]*model.body_ipos[fork,2]);locator=SupportLocator(model,fork,radius,float(config['contact']['friction'][0]),.05*weight)
    s={k:p[key].copy() for k,key in [('time_s','time_s'),('used_normal','exact_estimated_normal'),('y','exact_qpos'),('vy','exact_qvel')]}
    s['y']=p['exact_qpos'][:,1].copy();s['vy']=p['exact_qvel'][:,1].copy();s['x']=p['exact_qpos'][:,0].copy()
    s['observer_intrinsic_normal']=np.array([math.intrinsic(w[:3],w[3:],radius) for w in p['exact_observer_wrench']])
    s['last_facet_normal'],s['last_intrinsic_normal'],s['last_measurement_intrinsic_normal'],s['last_pressure_N']=recorded_normals(p,f,radius)
    for name,shape in [('reconstructed_normal',(count,3)),('carried_normal',(count,3)),('actual_up',(count,3)),('desired_up',(count,3)),('actual_omega_world',(count,3)),('desired_rate_body',(count,3)),('holding_reconstructed',(count,5)),('rolling_reconstructed',(count,5)),('preview_active_target',(count,5)),('stacked_singulars',(count,2)),('weighted_singulars',(count,2)),('world_cross_drive_columns',(count,5)),('base_equilibrium_quat',(count,4)),('shadow_raw_normal_presync_delta',(count,5)),('shadow_facet_presync_delta',(count,5)),('shadow_raw_desired_up',(count,3)),('shadow_facet_desired_up',(count,3))]:s[name]=np.full(shape,np.nan)
    s['lqr_blocks']=np.full((count,6,5),np.nan)
    for name in ['filter_is_rim','filter_hold_axis','loaded']:s[name]=np.zeros(count,bool)
    for name in ['world_cross_preference_authority','weak_axis_cross_alignment','reference_compatible_cross_m_s','measured_drive_compatible_cross_m_s','complete_no_slip_compatible_cross_m_s','filter_time_constant_s','raw_load_fraction','normal_component_error','holding_error','rolling_error','load_reconstruction_error','lqr_closure_error','command_ledger_error','reference_attitude_error_rad','body_orientation_error_parity']:
        s[name]=np.full(count,np.nan)
    s['preview_weights']=p['exact_sync_weights'].copy();s['requested']=p['exact_requested'].copy();s['applied']=p['exact_applied'].copy();s['previous_applied']=p['exact_previous_applied'].copy();s['reference_drive']=p['exact_allocation_drive_reference'].copy();s['reference_velocity']=p['exact_reference_velocity_m_s'].copy();s['inferred_loads']=p['exact_estimated_support_loads_N'].copy()
    for name in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta','clipping_command_delta']:s[name]=p['exact_'+name].copy()
    held_loads=np.zeros(4);cached_drive=np.zeros(5);carried=p['exact_estimated_normal'][0].copy();scale=np.asarray(definitions['rolling_preference_scale']);anchor_eq=None
    for i in range(count):
        data.qpos[:]=p['exact_qpos'][i];data.qvel[:]=p['exact_qvel'][i];data.time=float(t[i]);mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        fork_rotation=data.xmat[fork].reshape(3,3);carrier_rotation=data.xmat[carrier].reshape(3,3);axis=carrier_rotation[:,0].copy();shaft_axis=fork_rotation[:,1].copy()
        current=p['exact_estimated_support_loads_N'][i];touching=float(np.sum(current))>.001
        previous=p['exact_estimated_normal'][max(0,i-1)];is_rim=radius*abs(float(axis@previous))<=gap+definitions['gap_margin_m']
        both=np.sum(current)>0 and min(current[:2])>.05*np.sum(current);hold=bool(is_rim and both and np.linalg.norm(p['exact_qvel'][i,:2])<definitions['rim_hold_speed_m_s'])
        raw=s['observer_intrinsic_normal'][i];force=p['exact_observer_wrench'][i,:3];fraction=max(0.,float(raw@force))/weight if np.isfinite(raw).all() else 0.;loaded=fraction>.05
        predicted,_=math.normal_step(previous,raw,axis,is_rim,hold,loaded,normal_tau=.02,rim_tau=.2)
        if i==0:predicted=previous.copy()
        else:carried,_=math.normal_step(carried,raw,axis,is_rim,hold,loaded,normal_tau=.02,rim_tau=.2)
        s['reconstructed_normal'][i]=predicted;s['carried_normal'][i]=carried;s['normal_component_error'][i]=np.max(abs(predicted-p['exact_estimated_normal'][i]));s['filter_is_rim'][i]=is_rim;s['filter_hold_axis'][i]=hold;s['loaded'][i]=loaded;s['raw_load_fraction'][i]=fraction;s['filter_time_constant_s'][i]=.2 if is_rim else .02
        used=p['exact_estimated_normal'][i];actual_up=fork_rotation[:,2].copy();s['actual_up'][i]=actual_up;s['actual_omega_world'][i]=fork_rotation@p['exact_qvel'][i,3:6];s['desired_rate_body'][i]=p['exact_feedback_reference_qvel'][i,3:6]
        reference=p['exact_reference_quat'][i];s['desired_up'][i]=math.rotation(reference)[:,2]
        tilt=math.tilt_quat(used,p['exact_reference_acceleration_m_s2'][i],lean_factor,gravity)
        eq=math.unit(math.qmul(reference,math.qconj(tilt)));s['base_equilibrium_quat'][i]=eq
        if anchor_eq is None:anchor_eq=eq.copy()
        rebuilt=math.qmul(anchor_eq,tilt);s['reference_attitude_error_rad'][i]=np.linalg.norm(rebuilt-reference)
        if touching:held_loads=current.copy()
        support=math.support_command(used,held_loads,shaft_axis,axis,weight,radius);s['holding_reconstructed'][i]=support;s['holding_error'][i]=np.max(abs(support-p['exact_support_command'][i]))
        K=p['exact_feedback_gain'][i];error=p['exact_error'][i];blocks=math.lqr_blocks(K,error);s['lqr_blocks'][i]=np.array(list(blocks.values()));s['lqr_closure_error'][i]=np.max(abs(sum(blocks.values())-p['exact_lqr_command'][i]))
        presync=sum(p['exact_'+name][i] for name in ['equilibrium_command','rolling_feedforward','support_command','lqr_command'])
        requested=presync+sum(p['exact_'+name][i] for name in ['transition_command_delta','heading_command','fade_command_delta'])
        s['command_ledger_error'][i]=np.max(abs(requested-p['exact_requested'][i]));s['preview_active_target'][i]=math.preview_targets(presync,p['exact_transition_command_delta'][i],p['exact_sync_weights'][i])
        records=locator.records(data,*np.split(p['exact_observer_wrench'][i],2));loads=np.zeros(4);rows=[];record_load=[];rotation_terms=[]
        for record in records:
            name=record['name'];which=['shell_A','shell_B','belt_A','belt_B'].index(name[:-7]);loads[which]+=record['normal_force']
            J=np.zeros((3,model.nv));mujoco.mj_jac(model,data,J,None,record['pos'],record['body']);row=np.zeros((2,5));row[:,:3]=J[:2,6:9]
            if name.startswith('belt_'):row[:,3+(name.startswith('belt_B'))]=data.geom_xmat[record['geom']].reshape(3,3)[:2,1]
            rows.append(row);record_load.append(record['normal_force']);rotation_terms.append(J[:2,3:6]@p['exact_qvel'][i,3:6])
        s['load_reconstruction_error'][i]=np.max(abs(loads-current))
        if np.linalg.norm(p['exact_reference_velocity_m_s'][i])==0:drive=np.zeros(5)
        elif not touching:drive=cached_drive.copy()
        elif rows:drive=_rolling_allocation(np.vstack(rows),np.tile(-p['exact_reference_velocity_m_s'][i],len(rows)),0.)
        else:drive=np.zeros(5)
        if touching:cached_drive=drive.copy()
        s['rolling_reconstructed'][i]=drive;s['rolling_error'][i]=np.max(abs(drive-p['exact_allocation_drive_reference'][i]))
        if rows:
            matrix=np.vstack(rows);singular=np.linalg.svd(matrix*scale,compute_uv=False);s['stacked_singulars'][i]=singular[:2]
            shares=np.asarray(record_load)/np.sum(record_load);weighted=np.sum(shares[:,None,None]*np.asarray(rows),axis=0)
            U,sv,_=np.linalg.svd(weighted*scale,full_matrices=False);s['weighted_singulars'][i]=sv[:2];s['world_cross_drive_columns'][i]=weighted[1];s['world_cross_preference_authority'][i]=np.linalg.norm(weighted[1]*scale);s['weak_axis_cross_alignment'][i]=abs(U[1,-1])
            measured=np.r_[p['exact_qvel'][i,6:9],p['exact_previous_applied'][i,3:5]]
            s['reference_compatible_cross_m_s'][i]=-(weighted@p['exact_allocation_drive_reference'][i])[1]
            s['measured_drive_compatible_cross_m_s'][i]=-(weighted@measured)[1]
            s['complete_no_slip_compatible_cross_m_s'][i]=-(weighted@measured+np.sum(shares[:,None]*rotation_terms,axis=0))[1]
        yaw=float(np.arctan2(2*(p['exact_qpos'][i,3]*p['exact_qpos'][i,6]+p['exact_qpos'][i,4]*p['exact_qpos'][i,5]),1-2*(p['exact_qpos'][i,5]**2+p['exact_qpos'][i,6]**2)))
        yawq=np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)])
        for label,alternative in [('raw_normal',raw),('facet',s['last_facet_normal'][i])]:
            if not np.isfinite(alternative).all():continue
            q=math.qmul(eq,math.tilt_quat(alternative,p['exact_reference_acceleration_m_s2'][i],lean_factor,gravity));s['shadow_'+('raw_desired_up' if label=='raw_normal' else 'facet_desired_up')][i]=math.rotation(q)[:,2]
            target=p['exact_reference_qpos'][i].copy();target[3:7]=math.qmul(q,yawq);target[2]=p['exact_qpos'][i,2]
            dq=np.zeros(9);mujoco.mj_differentiatePos(model,dq,1.,target,p['exact_qpos'][i]);new_error=error.copy();new_error[3:6]=dq[3:6];new_error[6]=error[0]/radius-new_error[4]
            new_vertical=-float(alternative[:2]@p['exact_reference_velocity_m_s'][i])/max(alternative[2],.2);new_error[11]=p['exact_qvel'][i,2]-new_vertical
            alt_support=math.support_command(alternative,held_loads,shaft_axis,axis,weight,radius)
            s['shadow_'+label+'_presync_delta'][i]=alt_support-support-K@(new_error-error)
            if label=='raw_normal':
                # Direct reference-error consistency at the actual used target,
                # separate from the hypothetical normal replacement above.
                native_target=p['exact_reference_qpos'][i].copy();native_target[3:7]=math.qmul(reference,yawq);native_dq=np.zeros(9);mujoco.mj_differentiatePos(model,native_dq,1.,native_target,p['exact_qpos'][i]);s['body_orientation_error_parity'][i]=np.max(abs(native_dq[3:6]-error[3:6]))
    s['desired_cross_lean_deg']=np.degrees(np.arctan2(s['desired_up'][:,1],s['desired_up'][:,2]));s['actual_cross_lean_deg']=np.degrees(np.arctan2(s['actual_up'][:,1],s['actual_up'][:,2]));s['observer_normal_cross_deg']=np.degrees(np.arctan2(s['observer_intrinsic_normal'][:,1],s['observer_intrinsic_normal'][:,2]));s['used_normal_cross_deg']=np.degrees(np.arctan2(s['used_normal'][:,1],s['used_normal'][:,2]));s['facet_normal_cross_deg']=np.degrees(np.arctan2(s['last_facet_normal'][:,1],s['last_facet_normal'][:,2]))
    for name,a,b in [('used_vs_raw_observer_deg','used_normal','observer_intrinsic_normal'),('used_vs_facet_deg','used_normal','last_facet_normal'),('intrinsic_vs_facet_deg','last_intrinsic_normal','last_facet_normal'),('observer_vs_last_intrinsic_deg','observer_intrinsic_normal','last_intrinsic_normal'),('body_vs_desired_deg','actual_up','desired_up')]:s[name]=math.angle_deg(s[a],s[b])
    s['desired_cross_lean_rate_deg_s']=np.r_[np.nan,np.diff(s['desired_cross_lean_deg'])/.005];s['actual_cross_lean_rate_deg_s']=np.r_[np.nan,np.diff(s['actual_cross_lean_deg'])/.005]
    summaries={}
    selected=['y','vy','used_vs_raw_observer_deg','used_vs_facet_deg','intrinsic_vs_facet_deg','observer_vs_last_intrinsic_deg','body_vs_desired_deg','desired_cross_lean_deg','actual_cross_lean_deg','desired_cross_lean_rate_deg_s','world_cross_preference_authority','normal_component_error','holding_error','rolling_error','load_reconstruction_error','lqr_closure_error','command_ledger_error','reference_attitude_error_rad','body_orientation_error_parity']
    for name,(lo,hi) in definitions['windows_s'].items():
        mask=(t>=lo-1e-8)&(t<=hi+1e-8);held=mask&(t<hi-1e-8)&p['command_held_after_row']
        summaries[name]={key:math.stat(s[key][mask]) for key in selected};summaries[name].update(rim_slow_exposure_s=float(np.sum(s['filter_is_rim'][held])*.005),rim_axis_hold_exposure_s=float(np.sum(s['filter_hold_axis'][held])*.005),clipping_exposure_s=float(np.sum(np.any(p['exact_clipping_command_delta'][held]!=0,axis=1))*.005),samples=int(np.sum(mask)))
    onsets={f'abs_y_{threshold:g}m':math.first_dwell(t,s['y'],threshold) for threshold in definitions['onsets']['cross_thresholds_m']};onsets['abs_vy_0p01m_s']=math.first_dwell(t,s['vy'],.01)
    for key in ['observer_normal_cross_deg','used_normal_cross_deg','facet_normal_cross_deg','desired_cross_lean_deg','actual_cross_lean_deg']:onsets[key+'_abs_0p5deg']=math.first_dwell(t,s[key],.5)
    snapshots=[]
    for clock in definitions['snapshots_s']:
        i=int(np.argmin(abs(t-clock)));snapshots.append(dict(time_s=float(t[i]),signals={k:s[k][i] for k in ['x','y','vy','observer_intrinsic_normal','used_normal','last_facet_normal','last_intrinsic_normal','desired_cross_lean_deg','actual_cross_lean_deg','body_vs_desired_deg','filter_is_rim','filter_hold_axis','holding_reconstructed','lqr_blocks','requested','applied','previous_applied','inferred_loads','reference_drive','preview_weights','preview_active_target','world_cross_drive_columns','world_cross_preference_authority','shadow_raw_normal_presync_delta','shadow_facet_presync_delta']}))
    tolerance=definitions['integrity_tolerances'];checks=dict(normal_recurrence=float(np.nanmax(s['normal_component_error']))<=tolerance['normal_component'],holding_formula=float(np.nanmax(s['holding_error']))<=tolerance['holding_command'],rolling_reference=float(np.nanmax(s['rolling_error']))<=tolerance['rolling_reference'],inferred_record_loads=float(np.nanmax(s['load_reconstruction_error']))<=1e-10,lqr_blocks=float(np.nanmax(s['lqr_closure_error']))<=tolerance['command_ledger'],native_command_ledger=float(np.nanmax(s['command_ledger_error']))<=tolerance['command_ledger'],native_orientation_error=float(np.nanmax(s['body_orientation_error_parity']))<=1e-10)
    report=dict(case=case,model_constants=dict(radius_m=radius,gap_half_m=gap,weight_N=weight,lean_factor=lean_factor),checks=checks,all_checks_pass=all(checks.values()),windows=summaries,onsets_descriptive=onsets,snapshots=snapshots,reset_anchor_intrinsic_vs_stored_deg=float(math.angle_deg(s['observer_intrinsic_normal'][0],s['used_normal'][0])),carried_recurrence_component_error_max=float(np.max(abs(s['carried_normal']-s['used_normal']))),qualifications=['Desiredbodyup is intentionally distinctfrom terrainnormal: lean=-lean_factor*n_xy plusacceleration/g; theirangularseparation isnot a trackingerror.','Normal comparisons between instantaneouslastsolve/equivalentwrench/filteredobserver/controllerfilter mixdifferentphysical meanings/timing and are not pure causal delay estimates.','Crossdirectioncolumns/singularvalues usevelocityrates andnative preference scales, never motor torque inputs.','Shadowdelta changes onlynormal-derived lean/shaft-consistency/vertical-reference and holdingoutputs at same recordedstate/gain; preview untouched, no oraclecontroller/physical rerun.'])
    return report,s


def run(output):
    regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
    for group in ['source','inputs']:
        for name,expected in reg[group].items():assert bind(ROOT/name)==expected,name
    output.mkdir(parents=True,exist_ok=False);save(output/'registered_before_arrays.json',dict(registration=bind(regpath),source=reg['source'],inputs=reg['inputs']))
    try:
        import mujoco
        definitions=json.loads((HERE/'definitions.json').read_text());reports={};series={}
        with ExitStack() as stack:
            for name in ['mj_step','mj_forward','mj_collision','mj_contactForce','mj_inverse']:
                stack.enter_context(patch.object(mujoco,name,forbidden))
            for case in definitions['cases']:
                report,signals=reduce_case(case,definitions);reports[case]=report
                for key,value in signals.items():series[case+'__'+key]=value
        np.savez_compressed(output/'series.npz',**series)
        result=dict(iteration='I-110 control audit',definitions=definitions,cases=reports,all_reconstruction_checks_pass=all(r['all_checks_pass'] for r in reports.values()),physics_episodes=0,scope='Recorded state kinematics and algebra/filter reconstruction only; no live controller/observer/preview or dynamics integration.')
        save(output/'report.json',result)
        for group in ['source','inputs']:
            for name,expected in reg[group].items():assert bind(ROOT/name)==expected,name
        save(output/'artifact_manifest.json',{p.name:bind(p) for p in output.iterdir() if p.is_file()})
        if not result['all_reconstruction_checks_pass']:raise AssertionError('Control reconstruction failed; preserve stage and investigate')
        print(json.dumps(clean(dict(passed=True,cases={k:dict(checks=v['checks'],focus=v['windows']['focus'],onsets=v['onsets_descriptive']) for k,v in reports.items()})),indent=2))
    except BaseException:
        save(output/'failure.json',dict(traceback=traceback.format_exc(),physics_episodes=0));raise


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--register',action='store_true');parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.register:register()
    elif args.output is not None:run(args.output.resolve())
    else:parser.error('--register or --output required')
