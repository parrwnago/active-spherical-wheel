"""Independent I115 renderer04/closed diagnostic review; no rendering/physics."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import hashlib,importlib.util,json
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[3]
BASE=ROOT/'results/mars_contact_companion_20261130'
HERE=Path(__file__).resolve().parent

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return {'bytes':path.stat().st_size,'sha256':h.hexdigest()}
def load(path):return json.loads(Path(path).read_text())

def main():
    reg=load(BASE/'media/registered_stage04/registration.json')
    for name,value in reg['sources'].items():assert bind(ROOT/name)==value,name
    payload=BASE/'audit/derived_stage01/points.npz'
    p={key:value for key,value in np.load(payload,allow_pickle=False).items()}
    cfg=load(BASE/'media/config.json');assert cfg['load_threshold_N']==.05
    meta=load(BASE/'publication/normal_diagnostic_stage01/metadata.json')
    assert bind(payload)=={key:meta['payload'][key] for key in ('bytes','sha256')}
    for key in ('output','source_video','schedule'):
        d=meta[key];assert bind(ROOT/d['path'])=={k:d[k] for k in ('bytes','sha256')}
    observed=load(BASE/'publication/processes/normal_diagnostic/observed_exit.json')
    assert observed['actual_observed_exit_code']==0 and meta['frames']==601 and meta['endcard_frames']==0
    normal_review=load(BASE/'publication/normal_encoded_review_stage01/report.json')
    for item in normal_review['frames']:
        d=item['image'];assert bind(ROOT/d['path'])=={k:d[k] for k in ('bytes','sha256')}
    maps={};card_count=0
    for product,key in [('full','full_frame_to_payload'),('normal_diagnostic','normal_frame_to_payload')]:
        schedule=load(ROOT/cfg['products'][product]['schedule'])
        assert len(schedule)==len(p[key])
        for i,entry in enumerate(schedule):
            k=int(p[key][i])
            if entry['card']:assert k==-1;card_count+=1;continue
            assert int(p['source_row'][k])==entry['source_row']
            assert abs(float(p['time_s'][k])-entry['physical_time_s'])<1e-7
        maps[product]={'frames':len(schedule),'motion_frames':sum(not e['card'] for e in schedule)}
    assert card_count==50
    with np.load(ROOT/'results/mars_long_demonstration_20261129/campaign/mars_long_N/precision.npz',allow_pickle=False) as old:
        assert np.array_equal(old['exact_sync_weights'][p['source_row'],1:5],p['preview_saved_prep_weight'])
        assert np.array_equal(~old['command_held_after_row'][p['source_row']],p['terminal_new_command_unheld'])
    masks={
      'truth_patch_valid':(p['truth_patch_load_N']>.05)&np.isfinite(p['truth_patch_point_world']).all(axis=2),
      'truth_equivalent_valid':(p['truth_patch_load_N'].sum(axis=1)>.05)&np.isfinite(p['truth_equivalent_world']).all(axis=1),
      'observer_equivalent_valid':(p['observer_load_N'].sum(axis=1)>.05)&np.isfinite(p['observer_equivalent_world']).all(axis=1)}
    for key,value in masks.items():assert np.array_equal(value,p[key]),key
    # Independent mechanical-frame check against the actual renderer model;
    # the audit used the controller mirror, so named body numbering may differ.
    modelpath=ROOT/'results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/gazebo/mirror/model.xml'
    model=mujoco.MjModel.from_xml_path(str(modelpath));data=mujoco.MjData(model)
    ids=[int(mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)) for name in ['shell_A','shell_B','shell_A','shell_B']]
    # Belt model bodies are discovered through their named smooth geoms.
    ids=[int(model.geom_bodyid[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name+'_smooth')]) for name in ['shell_A','shell_B','belt_A','belt_B']]
    spot_times=[0.,6.2,607.6,607.7,617.8,630.,1052.595];spot=[];max_error=0.
    for t in spot_times:
        k=int(np.argmin(abs(p['time_s']-t)));q=p['qpos'][k];R=np.empty(9);mujoco.mju_quat2Mat(R,q[3:7]);R=R.reshape(3,3)
        normalized=q.copy();normalized[:3]=0.;normalized[3:7]=[1.,0.,0.,0.]
        data.qpos[:]=normalized;mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        current_root=(p['preview_mapped_current_world'][k]-q[:3])@R
        independent=np.empty((4,3))
        for j,body in enumerate(ids):
            c=p['preview_patch_position_world'][k,j];future_R=p['preview_patch_rotation_world'][k,j]
            local=future_R.T@(p['preview_future_world'][k,j]-c)
            independent[j]=data.xpos[body]+data.xmat[body].reshape(3,3)@local
        error=float(np.max(abs(current_root-independent)));max_error=max(max_error,error);assert error<1e-12
        finite=np.isfinite(p['preview_mapped_current_world'][k]).all(axis=1)
        shown=finite&(p['preview_exposed'][k]|(p['preview_saved_prep_weight'][k]>0))
        spot.append({'requested_time_s':t,'source_row':int(p['source_row'][k]),'time_s':float(p['time_s'][k]),
                     'truth_N':p['truth_patch_load_N'][k].tolist(),'observer_N':p['observer_load_N'][k].tolist(),
                     'saved_prep':p['preview_saved_prep_weight'][k].tolist(),'tau_ms':(p['preview_tau_s'][k]*1000).tolist(),
                     'shown':shown.tolist(),'exposed':p['preview_exposed'][k].tolist(),
                     'table_state':['EXP' if p['preview_exposed'][k,j] else 'EDGE' if shown[j] else 'hidden' for j in range(4)],
                     'equivalent_difference_mm':float(np.linalg.norm(p['truth_equivalent_world'][k]-p['observer_equivalent_world'][k])*1000),
                     'same_current_root_transform_error_m':error,'terminal_new_command_unheld':bool(p['terminal_new_command_unheld'][k])})
    assert spot[1]['table_state'][2]=='EDGE' and spot[1]['saved_prep'][2]>0
    assert spot[-1]['terminal_new_command_unheld']
    render=(BASE/'media/render.py').read_text();under=(BASE/'media/underbody.py').read_text()
    assert "weights=p['preview_saved_prep_weight'][k]" in under
    assert "shown=finite&(exposed|(weights>0))" in under
    assert "'diamond' if exposed[j] else 'dashed_diamond'" in under
    assert "Terminal preview: new command NOT held/applied" in render
    assert "q[:3]=0.;q[3:7]=[1,0,0,0]" in under and "return (points-np.asarray(qpos[:3]))@root_rotation(qpos)" in under
    report={'iteration':'I-115','passed':True,'scope':'Independent renderer04/smoke/closed normal-video provenance and frame semantics review. No video re-render, physics, new accuracy metric or source edit. Full encode remains separately owned/checked.',
      'review_source':bind(Path(__file__)),'renderer_registration':bind(BASE/'media/registered_stage04/registration.json'),
      'payload':bind(payload),'normal_video':meta['output'],'normal_process_actual_exit':0,
      'normal_frames':601,'frame_maps':maps,'outcome_card_count':50,'all_frame_source_row_maps_exact':True,
      'saved_positive_weights_unchanged':True,'display_family_threshold_N':.05,'all_saved_display_masks_verified':True,
      'maximum_spot_current_root_transform_error_m':max_error,'spot_states':spot,
      'visual_views_reviewed':['publication/normal_encoded_review_stage01/encoded_00152.png',
                               'publication/smoke_stage04_active/contact_panel_smoke.png',
                               'publication/smoke_stage04/outcome_card_layout_smoke.png'],
      'visual_findings':['607.60s encoded overlay agrees with payload: actual beltA support versus shellA observer, tau≈7.5ms shown8ms; equivalent difference rounds1.47mm.',
                         '6.20s smoke shows dashed beltA EDGE candidate and saved preparation≈.64 with120ms selector; no exposure/contact-probability claim.',
                         'Terminal outcome panel explicitly labels the new command unheld/applied=false and holds final recorded state.',
                         'Solid exposed candidates OR dashed finite positive-preparation unexposed candidates implement the later selection qualification; audit exposed-only mask is preserved.'],
      'no_source_or_old_study_changes':True,'no_new_physics_or_metrics':True}
    with (HERE/'report.json').open('x') as f:json.dump(report,f,indent=2,sort_keys=True);f.write('\n')
    print(json.dumps({k:report[k] for k in ['passed','normal_frames','frame_maps','maximum_spot_current_root_transform_error_m','normal_video']},indent=2))

if __name__=='__main__':main()
