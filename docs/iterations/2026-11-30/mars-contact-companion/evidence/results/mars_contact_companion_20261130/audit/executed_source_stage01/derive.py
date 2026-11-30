"""I115 logged contacts and offline native geometric-preview reconstruction."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,zipfile
import numpy as np
import mujoco
from spherical_wheel.contact_sensing import SupportLocator,measure_records
from spherical_wheel.synchronization import ContactSynchronizer
from spherical_wheel.offroad_control import OffroadParams

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/mars_long_demonstration_20261129'
CASE=OLD/'campaign/mars_long_N'
OUT=HERE/'derived_stage01'
FAMILIES=('shell_A','shell_B','belt_A','belt_B')
DISPLAY_LOAD_N=.05

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return {'bytes':path.stat().st_size,'sha256':h.hexdigest()}
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(path):return json.loads(Path(path).read_text())
def schema(path):
    out={}
    with zipfile.ZipFile(path) as archive:
        for entry in archive.infolist():
            with archive.open(entry) as f:
                version=np.lib.format.read_magic(f)
                shape,order,dtype=np.lib.format._read_array_header(f,version)
            out[entry.filename.removesuffix('.npy')]={'shape':list(shape),'dtype':str(dtype),'fortran_order':bool(order)}
    return out

def main():
    OUT.mkdir(parents=True,exist_ok=False)
    protocol=load(OLD/'protocol/frozen_stage01/protocol.json')
    imported=['src/spherical_wheel/contact_sensing.py','src/spherical_wheel/synchronization.py',
              'src/spherical_wheel/offroad_control.py','src/spherical_wheel/mirror.py',
              'src/spherical_wheel/contact_kinematics.py','src/spherical_wheel/gazebo/plant.py',
              'src/spherical_wheel/offroad_experiments.py']
    for name in imported:assert bind(ROOT/name)['sha256']==protocol['source_sha256'][name],name
    fullpath=OLD/'publication/full_stage01/display_schedule.json'
    normalpath=OLD/'publication/diagnostic_posthoc_stage01/display_schedule.json'
    paths=[Path(__file__),CASE/'precision.npz',CASE/'rollout.npz',fullpath,normalpath,
           CASE/'workspace/mirror/model_offroad.xml',CASE/'workspace/mirror/model_config.json',
           OLD/'protocol/frozen_stage01/protocol.json',*[ROOT/name for name in imported]]
    paths+=sorted((CASE/'workspace/mirror').glob('meshes/*'))
    paths=[p for p in paths if p.is_file()]
    bindings={str(p.relative_to(ROOT)):bind(p) for p in paths}
    save(OUT/'registered_before_arrays.json',{'iteration':'I-115','inputs_and_source':bindings,
        'scope':'Post-I114 visualization audit. Schemas/sources and I114 outcomes already known. '
                'Derived preview points are offline reconstructions of native constant-velocity local-plane geometry, '
                'not logged online forecast points, future truth or a new physical experiment. '
                'No observer/controller update or dynamics step is executed.'})
    full=load(fullpath);normal=load(normalpath)
    rows=np.array(sorted({int(x['source_row']) for schedule in (full,normal) for x in schedule if not x.get('card',False)}),np.int64)
    keynames=['time_s','exact_qpos','exact_qvel','exact_previous_applied','exact_input_bounds',
              'exact_observer_wrench','exact_estimated_normal','exact_estimated_support_loads_N',
              'exact_estimated_contact_point_m','exact_sync_weights','truth_time_s','truth_patch_loads_N',
              'truth_patch_points_m','truth_patch_contact_counts','truth_equivalent_point_m','command_held_after_row']
    with np.load(CASE/'precision.npz',allow_pickle=False) as z:raw={k:z[k].copy() for k in keynames}
    with np.load(CASE/'rollout.npz',allow_pickle=False) as z:
        logged_estimated_points=z['estimated_contact_points_m'][rows].copy()
        fork_load_all=z['fork_load_N'].copy()
    assert np.array_equal(raw['time_s'],raw['truth_time_s']) and len(raw['time_s'])==210520
    assert np.all(np.isfinite(raw['exact_qpos'])) and np.all(np.isfinite(raw['exact_qvel']))
    estimated_total=raw['exact_estimated_support_loads_N'].sum(axis=1)
    records_present=estimated_total>0.
    last_loaded=np.maximum.accumulate(np.where(records_present,np.arange(len(records_present)), -1))
    # The reset plane would need reset-estimator metadata if the prefix had no
    # estimated record. This run is initialized loaded; do not invent a reset.
    assert last_loaded[0]==0
    selected_last=last_loaded[rows]
    model=mujoco.MjModel.from_xml_path(str(CASE/'workspace/mirror/model_offroad.xml'))
    data=mujoco.MjData(model);model.opt.disableflags|=int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    fork=int(mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork'))
    carrier=int(mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'carrier'))
    config=load(CASE/'workspace/mirror/model_config.json');radius=float(config['geometry']['sphere_radius_m'])
    params=OffroadParams(mode='hardware',rolling_allocation='least_squares',track_contact_point=False)
    weight=float(model.body_subtreemass[fork])*abs(float(config['simulation']['gravity_m_s2'][2]))
    locator=SupportLocator(model,fork,radius,float(config['contact']['friction'][0]),params.support_min_load_fraction*weight)
    plant=SimpleNamespace(model=model,data=data,bounds=np.asarray([1.5,.6,.6,.6,.6]),last_input=np.zeros(5),fork_id=fork)
    synchronizer=ContactSynchronizer(plant)
    patch_bodies=np.array([p['body'] for p in synchronizer._patches],int)
    belt_ids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name+'_smooth') for name in ('belt_A','belt_B')]
    m=len(rows);result={'source_row':rows,'time_s':raw['time_s'][rows],
        'qpos':raw['exact_qpos'][rows],'qvel':raw['exact_qvel'][rows],
        'truth_patch_point_world':raw['truth_patch_points_m'][rows],
        'truth_patch_load_N':raw['truth_patch_loads_N'][rows],
        'truth_contact_counts':raw['truth_patch_contact_counts'][rows],
        'truth_equivalent_world':raw['truth_equivalent_point_m'][rows],
        'observer_equivalent_world':raw['exact_estimated_contact_point_m'][rows],
        'observer_load_N':raw['exact_estimated_support_loads_N'][rows],
        'preview_saved_prep_weight':raw['exact_sync_weights'][rows,1:5],
        'held_plane_normal_world':raw['exact_estimated_normal'][selected_last],
        'held_plane_point_world':raw['exact_qpos'][selected_last,:3]-radius*raw['exact_estimated_normal'][selected_last],
        'held_plane_last_update_row':selected_last,'held_plane_age_s':raw['time_s'][rows]-raw['time_s'][selected_last],
        'fork_load_N':fork_load_all[rows].astype(float),
        'terminal_new_command_unheld':~raw['command_held_after_row'][rows],
        'observer_records_present':records_present[rows]}
    for key in ('observer_patch_point_world','preview_future_world','preview_mapped_current_world'):
        result[key]=np.full((m,4,3),np.nan)
    result['current_patch_position_world']=np.empty((m,4,3));result['current_patch_rotation_world']=np.empty((m,4,3,3))
    result['preview_patch_position_world']=np.empty((m,4,3));result['preview_patch_rotation_world']=np.empty((m,4,3,3))
    result['current_root_position_world']=np.empty((m,3));result['current_root_rotation_world']=np.empty((m,3,3))
    for key in ('preview_tau_s','preview_margin_m','preview_current_margin_m','preview_gap_m','preview_reconstructed_prep_weight'):
        result[key]=np.empty((m,4))
    for key in ('preview_exposed','preview_current_exposed','preview_approaching'):
        result[key]=np.empty((m,4),bool)
    validation={'observer_load_max_error_N':0.,'observer_equivalent_max_error_m':0.,
                'observer_patch_float32_max_error_m':0.,'saved_weight_max_error':0.,
                'pullback_local_coordinate_max_error_m':0.,'inverse_transform_max_error_m':0.,
                'direct_selector_time_max_error_s':0.,'direct_margin_max_error_m':0.,
                'mapped_surface_radius_max_error_m':0.,'mapped_patch_margin_max_error_m':0.,
                'mapped_exposed_band_violations':0}
    for index,row in enumerate(rows):
        data.qpos[:]=raw['exact_qpos'][row];data.qvel[:]=raw['exact_qvel'][row];data.time=float(raw['time_s'][row])
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        np.testing.assert_allclose(data.xpos[fork],raw['exact_qpos'][row,:3],atol=1e-14,rtol=0)
        for g in range(model.ngeom):
            if (mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,g) or '').startswith('belt_'):model.geom_surfacevel[g,:]=0.
        model.geom_surfacevel[belt_ids,1]=raw['exact_previous_applied'][row,3:]
        for g in range(model.ngeom):
            name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,g) or ''
            if name.startswith('belt_A') or name.startswith('belt_B'):
                model.geom_surfacevel[g,1]=raw['exact_previous_applied'][row,3+(1 if name.startswith('belt_B') else 0)]
        records=locator.records(data,raw['exact_observer_wrench'][row,:3],raw['exact_observer_wrench'][row,3:])
        assert bool(records)==bool(records_present[row])
        measurement=measure_records(plant,records)
        loads=np.array([measurement['loads_N'][name] for name in FAMILIES])
        validation['observer_load_max_error_N']=max(validation['observer_load_max_error_N'],float(np.max(abs(loads-result['observer_load_N'][index]))))
        validation['observer_equivalent_max_error_m']=max(validation['observer_equivalent_max_error_m'],float(np.max(abs(measurement['point_m']-result['observer_equivalent_world'][index]))))
        for record in records:
            family=next(i for i,name in enumerate(FAMILIES) if record['name'].startswith(name))
            result['observer_patch_point_world'][index,family]=record['pos']
        finite=np.isfinite(logged_estimated_points[index])
        assert np.array_equal(finite,np.isfinite(result['observer_patch_point_world'][index]))
        if np.any(finite):
            error=np.max(abs(result['observer_patch_point_world'][index].astype(np.float32)[finite]-logged_estimated_points[index][finite]))
            validation['observer_patch_float32_max_error_m']=max(validation['observer_patch_float32_max_error_m'],float(error))
        plane=(result['held_plane_point_world'][index],result['held_plane_normal_world'][index])
        native=synchronizer.preview(np.zeros(5),records=records,ground=plane)
        result['current_patch_position_world'][index]=data.xpos[patch_bodies]
        result['current_patch_rotation_world'][index]=data.xmat[patch_bodies].reshape(4,3,3)
        result['current_root_position_world'][index]=data.xpos[fork]
        result['current_root_rotation_world'][index]=data.xmat[fork].reshape(3,3)
        validation['saved_weight_max_error']=max(validation['saved_weight_max_error'],float(np.max(abs(np.asarray(native['blend_weights'])[1:5]-result['preview_saved_prep_weight'][index]))))
        # Independent selector: direct dot-product band margins over exactly
        # the native adaptive constant-velocity sample grid, no future truth.
        count=min(16,max(4,int(np.ceil(max(1.,float(np.max(abs(data.qvel[3:]))))*.12/.15))))
        times=np.linspace(0.,.12,count+1);candidate_margins=[]
        for elapsed in times:
            predicted=data.qpos.copy();mujoco.mj_integratePos(model,predicted,data.qvel,float(elapsed))
            synchronizer._kinematics(predicted);values=[]
            for patch in synchronizer._patches:
                axis=synchronizer._data.xmat[patch['body']].reshape(3,3)[:,0]
                coordinate=patch['sign']*float((-patch['radius']*plane[1])@axis)
                values.append(min(coordinate-patch['lower'],patch['upper']-coordinate) if patch['name'].startswith('shell') else coordinate-patch['lower'])
            candidate_margins.append(values)
        candidate_margins=np.asarray(candidate_margins)
        for k,(patch,target) in enumerate(zip(synchronizer._patches,native['targets'])):
            future=candidate_margins[1:,k];exposed=np.flatnonzero(future>=0.);chosen=1+(int(exposed[0]) if len(exposed) else int(np.argmax(future)))
            validation['direct_selector_time_max_error_s']=max(validation['direct_selector_time_max_error_s'],abs(float(times[chosen])-target['lookahead_s']))
            validation['direct_margin_max_error_m']=max(validation['direct_margin_max_error_m'],abs(float(candidate_margins[chosen,k])-target['predicted_patch_margin_m']))
            predicted=data.qpos.copy();mujoco.mj_integratePos(model,predicted,data.qvel,target['lookahead_s']);synchronizer._kinematics(predicted)
            c=synchronizer._data.xpos[patch['body']].copy();R=synchronizer._data.xmat[patch['body']].reshape(3,3).copy()
            p=c-patch['radius']*plane[1];local=R.T@(p-c)
            nowc=result['current_patch_position_world'][index,k];nowR=result['current_patch_rotation_world'][index,k]
            mapped=nowc+nowR@local
            result['preview_future_world'][index,k]=p;result['preview_mapped_current_world'][index,k]=mapped
            result['preview_patch_position_world'][index,k]=c;result['preview_patch_rotation_world'][index,k]=R
            validation['pullback_local_coordinate_max_error_m']=max(validation['pullback_local_coordinate_max_error_m'],float(np.max(abs(nowR.T@(mapped-nowc)-local))))
            roundtrip=c+R@(nowR.T@(mapped-nowc))
            validation['inverse_transform_max_error_m']=max(validation['inverse_transform_max_error_m'],float(np.max(abs(roundtrip-p))))
            validation['mapped_surface_radius_max_error_m']=max(validation['mapped_surface_radius_max_error_m'],abs(float(np.linalg.norm(mapped-nowc))-patch['radius']))
            coordinate=patch['sign']*float((mapped-nowc)@nowR[:,0])
            mapped_margin=min(coordinate-patch['lower'],patch['upper']-coordinate) if patch['name'].startswith('shell') else coordinate-patch['lower']
            validation['mapped_patch_margin_max_error_m']=max(validation['mapped_patch_margin_max_error_m'],abs(mapped_margin-target['predicted_patch_margin_m']))
            validation['mapped_exposed_band_violations']+=int(target['predicted_exposed'] and mapped_margin < -1e-11)
            for key,field in [('preview_tau_s','lookahead_s'),('preview_margin_m','predicted_patch_margin_m'),('preview_current_margin_m','current_patch_margin_m'),('preview_gap_m','predicted_support_gap_m'),('preview_reconstructed_prep_weight','blend_weight'),('preview_exposed','predicted_exposed'),('preview_current_exposed','currently_exposed'),('preview_approaching','approaching')]:result[key][index,k]=target[field]
    result['truth_patch_valid']=(result['truth_patch_load_N']>DISPLAY_LOAD_N)&np.all(np.isfinite(result['truth_patch_point_world']),axis=2)
    result['truth_equivalent_valid']=(result['truth_patch_load_N'].sum(axis=1)>DISPLAY_LOAD_N)&np.all(np.isfinite(result['truth_equivalent_world']),axis=1)
    result['observer_patch_valid']=(result['observer_load_N']>DISPLAY_LOAD_N)&np.all(np.isfinite(result['observer_patch_point_world']),axis=2)
    result['observer_equivalent_valid']=(result['observer_load_N'].sum(axis=1)>DISPLAY_LOAD_N)&np.all(np.isfinite(result['observer_equivalent_world']),axis=1)
    result['preview_valid']=result['preview_exposed']&np.all(np.isfinite(result['preview_mapped_current_world']),axis=2)
    for name,schedule in [('full_frame_to_payload',full),('normal_frame_to_payload',normal)]:
        result[name]=np.array([-1 if x.get('card',False) else int(np.searchsorted(rows,int(x['source_row']))) for x in schedule],np.int64)
    assert validation['saved_weight_max_error']<1e-10 and validation['observer_load_max_error_N']<1e-9 and validation['observer_equivalent_max_error_m']<1e-10
    assert validation['direct_selector_time_max_error_s']==0. and validation['direct_margin_max_error_m']<1e-12 and validation['inverse_transform_max_error_m']<1e-12
    assert validation['mapped_surface_radius_max_error_m']<1e-12 and validation['mapped_patch_margin_max_error_m']<1e-12 and validation['mapped_exposed_band_violations']==0
    np.savez_compressed(OUT/'points.npz',**result)
    for name,value in bindings.items():assert bind(ROOT/name)==value,name
    save(OUT/'field_schema.json',{key:{'shape':list(value.shape),'dtype':str(value.dtype)} for key,value in result.items()})
    report={'iteration':'I-115','passed':True,'scope':'Provenance/frame/timing/native-selector reconstruction audit only; NOT estimator accuracy, future-contact accuracy or a new physics experiment.',
        'original_rows':len(raw['time_s']),'derived_unique_rows':m,'family_order':list(FAMILIES),'display_family_load_threshold_N':DISPLAY_LOAD_N,
        'original_precision_schema':schema(CASE/'precision.npz'),'original_rollout_schema':schema(CASE/'rollout.npz'),
        'validation':validation,'no_future_truth_in_preview':True,'no_dynamics_steps':True,'primary_command_for_geometry_weight_validation':'zero placeholder; native geometry/weights do not depend on primary command. Commands are not replayed.',
        'estimated_empty_rows_all5ms':int((~records_present).sum()),'held_plane_max_age_s_all5ms':float(np.max(raw['time_s']-raw['time_s'][last_loaded])),
        'fork_positive_rows_all5ms':int((fork_load_all>0).sum()),'fork_load_max_N':float(fork_load_all.max()),
        'fork_above_display_threshold_rows_all5ms':int((fork_load_all>DISPLAY_LOAD_N).sum()),
        'logged_truth_timing':'At control state t, physical contact records from most recent1ms solver PostUpdate; logged at t, not interval-average. t0 is reset-solve evidence. No full1ms force trace saved.',
        'observer_timing':'At state t, saved filtered momentum residual uses state increment and previous applied5ms command. SupportLocator is current-pose stateless mapping; filtered normal and held-plane history remain distinct.',
        'point_qualification':'Four family pressure-weighted centroids and one equivalent centre; individual contact positions, surface normals and pressure distributions are not saved. Means can lie inside the wheel/multi-contact region.',
        'preview_qualification':'Offline exact frozen-native CV/local-plane virtual support reconstruction within≤120ms. Each patch chooses its own time. Hollow markers are candidates; saved preparation weights are not contact probabilities or future force/load predictions.',
        'mapping_equation':'p_draw_W=c_b(t)+R_b(t) R_b(pred_tau)^T [p_future_W-c_b(pred_tau)]; current root/underside coordinates R_root(t)^T[p_draw_W-c_root(t)].',
        'truth_and_observer_world_to_body':'p_B=R_B(t)^T[p_W-c_B(t)] using the SAME saved current qpos, not future pose.',
        'validity':'Display family sums>.05N and finite points. Truth count field counts individual contacts>.05N while centroids include all nonnegative pressure; the count is not a centroid validity mask. No-load fallback points suppressed. Preview requires predicted_exposed and finite; positive saved prep weight only highlights preparation.',
        'endcards':'Frame-to-payload index−1 means preserve an explicit outcome card, not new motion. Terminal source-row preview was calculated by an unheld new command and is labeled.',
        'source_inputs_unchanged':True,'points':bind(OUT/'points.npz')}
    save(OUT/'report.json',report);save(OUT/'artifact_manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()})
    print(json.dumps({k:report[k] for k in ['passed','derived_unique_rows','validation','estimated_empty_rows_all5ms','held_plane_max_age_s_all5ms','fork_positive_rows_all5ms','fork_load_max_N','points']},indent=2))

if __name__=='__main__':main()
