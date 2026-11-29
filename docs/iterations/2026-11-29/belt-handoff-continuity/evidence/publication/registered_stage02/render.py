"""I108 full45s two-panel recorded-pose comparison; no physical replay."""
from pathlib import Path
from datetime import datetime,timezone
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,os,shutil,sys
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
OLD=ROOT/'results/tangent_heading_routes_20261127'
I94=ROOT/'results/gap_hold_probe_20261128/publication/render.py'
WIDTH,HEIGHT,PANEL_WIDTH,RENDER_HEIGHT=1600,1080,800,500
FPS,SPEED=20,2.
WINDOW=[0.,45.]
KINDS={kind:dict(case='straight_m100_N',route='straight',candidate='S',phase=-1.,yaw=113.,nominal_stop_s=45.,label='Belt handoff continuity',window=window,speed=speed) for kind,window,speed in [('full',[0.,45.],2.),('event',[20.,24.],1.)]}
REGISTRATION=HERE/'registered_stage02/registration.json'


def module(path,name):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);sys.modules[name]=m;s.loader.exec_module(m);return m


legacy=module(I94,'_i108_unchanged_i94_display_helpers')
binding,clean,save,source_index=legacy.binding,legacy.clean,legacy.save,legacy.source_index


def moments(kind):
    cfg=KINDS[kind];lo,hi=cfg['window'];return lo+np.arange(round((hi-lo)*FPS/cfg['speed'])+1)*cfg['speed']/FPS


def sources():
    paths=[Path(__file__).resolve(),I94,*legacy.dependencies(),
        ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py',
        OLD/'evaluation/metrics.py']
    return {str(p.relative_to(ROOT)):binding(p) for p in paths}


def preregister():
    out=REGISTRATION.parent;out.mkdir(parents=True,exist_ok=False)
    save(REGISTRATION,dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),source=sources(),
        new_arrays_read=False,kinds=KINDS,fps=FPS,frames={k:len(moments(k)) for k in KINDS},
        source_grid='Full100ms/event50ms spacing selects exact5msloggedposes, inclusivefixedwindows.',planned_native='results/belt_handoff_continuity_20261129/campaign/straight_m100_N',planned_candidate='results/belt_handoff_continuity_20261129/campaign/straight_m100_S',
        selection='Fixedfull0–45at2x andevent20–24at1x; retainfullpostevent/goalhold. No outcome-dependent cuts.',
        camera='One fixed shared world-up camera perpair coveringfullactual/reference/plannedpath extents.',
        boundary='RecordedGazebo/DARTposesonly; MuJoCodisplayonly,nocontroller/observer/dynamicsreplay.',
        score='Actualusedtarget,branchrawnativeandsaveduntreatednativetargetscoresseparate; physicalpressurelastsolve; previousheldinput; terminalnewcommandUNHELD.',
        phase='Original45sstraight; actualgoalhold35–45; declaredcandidatepolicyfrom20s onward; noautomaticacceptance.'))
    shutil.copy2(Path(__file__),out/'render.py');print(json.dumps(dict(registration=str(REGISTRATION),**binding(REGISTRATION))))


def paths(outer,case):
    inner=outer/'child/campaign/runs'/case
    return dict(outer=outer,precision=inner/'precision.npz',rollout=inner/'rollout.npz',
        provenance=inner/'provenance.json',config=inner/'source_snapshot/config/model.yaml',
        outcome=outer/'outcome.json',features=outer/'feature_rows.jsonl',manifest=outer/'artifact_manifest.json')


def inputs(args):
    assert json.loads(REGISTRATION.read_text())['source']==sources()
    cfg=KINDS[args.kind];ps={name:paths(p.resolve(),cfg['case']) for name,p in [('native',args.native),('candidate',args.candidate)]}
    bindings={str(REGISTRATION.relative_to(ROOT)):binding(REGISTRATION)};models={};protocol=None
    for label,p in ps.items():
        manifest=json.loads(p['manifest'].read_text())['files'];outcome=json.loads(p['outcome'].read_text())
        assert outcome['iteration']=='I-108' and outcome['physical_horizon_reached'] and outcome['integrity_passed']
        assert abs(outcome['actual_end_s']-45.)<1e-8 and outcome['precision_rows']==9001 and not outcome['physical_failure']
        assert outcome['job']['case_id']==cfg['case'] and outcome['job']['variant']==('N' if label=='native' else cfg['candidate'])
        if label=='native':assert outcome['native_all79_exact']
        if protocol is None:protocol=outcome['protocol_sha256']
        assert outcome['protocol_sha256']==protocol
        for key in ['precision','rollout','provenance','config','outcome','features']:
            f=p[key];assert binding(f)==manifest[str(f.relative_to(p['outer']))];bindings[str(f.relative_to(ROOT))]=binding(f)
        bindings[str(p['manifest'].relative_to(ROOT))]=binding(p['manifest'])
        prov=json.loads(p['provenance'].read_text());models[label]={}
        for key in ['mirror_xml','physical_sdf']:
            f=Path(prov['models'][key]).resolve();assert f.is_relative_to(p['outer']) and binding(f)==manifest[str(f.relative_to(p['outer']))]
            models[label][key]=str(f);bindings[str(f.relative_to(ROOT))]=binding(f)
    yard=ROOT/'assets/gazebo/third_party/leo_simulator-ros2/leo_gz_worlds/models/marsyard2021_terrain'
    for f in [yard/'dem/marsyard_terrain_hm.tif',*[yard/'meshes'/f'{name}.obj' for name in ['lava','rocks_big','rocks_medium']]]:bindings[str(f.relative_to(ROOT))]=binding(f)
    stage=args.output.resolve();stage.mkdir(parents=True,exist_ok=False)
    save(stage/'registered_before_arrays.json',dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),source=sources(),inputs=bindings,models=models,kind=args.kind,settings=cfg,frames=len(moments(args.kind)),physical_window_s=cfg['window'],speed=cfg['speed']))
    return stage,ps,models,bindings


def load(p,orientation,metrics,route):
    names=dict(time_s='time_s',qpos='exact_qpos',qvel='exact_qvel',reference_xy='exact_reference_xy',reference_quat='exact_reference_quat',
        desired_velocity='exact_reference_velocity_m_s',true_load='truth_patch_loads_N',inferred_load='exact_estimated_support_loads_N',previous_input='exact_previous_applied',requested='exact_requested',applied='exact_applied',lqr='exact_lqr_command',ff='exact_rolling_feedforward')
    with np.load(p['precision'],allow_pickle=False) as z:log={k:z[v].copy() for k,v in names.items()}
    with np.load(p['rollout'],allow_pickle=False) as z:
        log['ground_height_m']=z['ground_height_m'].astype(float)
        for key in ['time_s','qpos','qvel','reference_xy']:assert np.array_equal(z[key],log[key].astype(z[key].dtype))
    features=[json.loads(s) for s in p['features'].read_text().splitlines()]
    assert len(features)==len(log['time_s'])==9001 and abs(log['time_s'][-1]-45.)<1e-8
    assert max(abs(r['time_s']-t) for r,t in zip(features,log['time_s']))<1e-10
    raw=np.array([r['raw_native_reference_quat'] for r in features])
    signals=orientation(log['qpos'],log['qvel'],log['reference_quat'])
    raw_error=orientation(log['qpos'],log['qvel'],raw)['native_up_error_deg']
    path=metrics.legacy.geometric_polyline(route,4097)
    return dict(log=log,features=features,signals=signals,raw_up_error_deg=raw_error,path_error_m=metrics.legacy.polyline_distance(log['qpos'][:,:2],path))


def composite(moment,runs,plant,renderer,camera,option,viewer,trusted,kind):
    from PIL import Image,ImageDraw
    cfg=KINDS[kind];frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame);schedule=[]
    draw.text((20,14),f'I-108 | straight | phase -1 rad | t={moment:06.3f} s | {cfg["speed"]:g}x',font=trusted.font(25),fill=(238,243,249))
    draw.text((20,49),'Recorded Gazebo Harmonic / DART poses; same map, LQR, observer, caps and path',font=trusted.font(18),fill=(182,196,210))
    for col,(label,run) in enumerate(runs.items()):
        left=col*PANEL_WIDTH;log=run['log'];sig=run['signals'];i=int(round(moment/.005));assert abs(log['time_s'][i]-moment)<1e-8
        title='Native baseline N' if label=='native' else 'Candidate S: continuous belt handoff'
        draw.text((left+13,84),title,font=trusted.font(22),fill=(238,243,249))
        frame.paste(Image.fromarray(viewer._draw(plant,renderer,log,i,camera,option,True)),(left,116))
        truth=log['true_load'][i];inferred=log['inferred_load'][i];feat=run['features'][i].get('feature',{})
        raw=feat.get('native_requested',log['requested'][i]);rawB=float(raw[4]);nativeB=float(feat.get('native_applied',log['applied'][i])[4]);usedB=float(log['applied'][i,4]);matching=feat.get('matching_B');alpha=feat.get('alpha_after');slew=feat.get('slew_limited')
        lines=[f'Timed / path error: {1000*np.linalg.norm(log["qpos"][i,:2]-log["reference_xy"][i]):6.1f} / {1000*run["path_error_m"][i]:6.1f} mm',
            f'XY speed / desired: {1000*np.linalg.norm(log["qvel"][i,:2]):6.2f} / {1000*np.linalg.norm(log["desired_velocity"][i]):6.2f} mm/s',
            f'Body tilt / native up error: {sig["tilt_deg"][i]:5.2f} / {sig["native_up_error_deg"][i]:5.2f} deg',
            f'Total platform angular speed: {sig["total_angular_deg_s"][i]:6.2f} deg/s',
            f'Physical shell A / B load: {truth[0]:6.2f} / {truth[1]:6.2f} N',
            f'Physical belt A / B load: {truth[2]:6.2f} / {truth[3]:6.2f} N',
            f'Inferred shell B / belt B: {inferred[1]:6.2f} / {inferred[3]:6.2f} N',
            f'B request / native clip / used: {rawB:+.3f} / {nativeB:+.3f} / {usedB:+.3f} m/s',
            f'Native LQR-B / rolling FF-B: {log["lqr"][i,4]:+.4f} / {log["ff"][i,4]:+.4f} m/s',
            ('Matching B / takeover alpha / slew: native' if label=='native' else f'Matching B {"fallback" if matching is None else format(matching,"+.3f")} | alpha {alpha:.3f} | slew {slew}'),
            f'Up error to raw / saved N target: {run["raw_up_error_deg"][i]:5.2f} / {run["saved_native_up_error_deg"][i]:5.2f} deg']
        for j,line in enumerate(lines):draw.text((left+13,640+j*24),line,font=trusted.font(17),fill=(230,235,241))
        terminal=i==len(log['time_s'])-1
        draw.text((left+13,928),'Terminal emitted command UNHELD.' if terminal else 'New command acts after this recorded state.',font=trusted.font(17),fill=(224,183,110))
        if col:draw.line((left,84,left,960),fill=(81,94,105),width=2)
        schedule.append(dict(panel=label,source_row=i,physical_time_s=moment,recorded_pose_time_s=float(log['time_s'][i]),terminal_new_command_unheld=terminal))
    draw.text((20,980),'Orange: reference | Cyan: actual trail | same physical time | fixed shared world-up camera',font=trusted.font(21),fill=(236,190,114))
    draw.text((20,1017),'Pressure: last solve only. Candidate output intervention is separately declared; native feedback/observer/preview stay live.',font=trusted.font(18),fill=(186,199,211))
    draw.text((20,1050),'B request: before amplitude clip | native clip: bounded before handoff | used: final applied speed. No dynamics replay.',font=trusted.font(17),fill=(166,180,193))
    return np.asarray(frame),schedule

def decode(video,stage,selected,kind):
    import imageio_ffmpeg
    from PIL import Image
    original=binding(video);reader=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(reader);saved=[];count=0
    assert meta['size']==(WIDTH,HEIGHT) and meta['fps']==FPS
    for i,data in enumerate(reader):
        count=i+1
        if i in selected:
            name=f'decoded_{i:04d}_{moments(kind)[i]:06.2f}s.jpg';Image.frombytes('RGB',meta['size'],data).save(stage/name,quality=95);saved.append(name)
    assert count==len(moments(kind)) and binding(video)==original and abs(meta['duration']-count/FPS)<=.03
    return dict(**original,all_frames_decoded=True,frames=count,duration_s=meta['duration'],saved_frames=saved)


def run(args):
    stage,ps,models,bindings=inputs(args);cfg=KINDS[args.kind]
    i91=module(legacy.I91,'_i108_display_orientation');trusted=module(legacy.TRUSTED,'_i108_trusted_display');geometry=module(legacy.GEOMETRY,'_i108_robot_geometry');route=module(legacy.ROUTE,'_i108_original_route');metrics=module(ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py','_i108_display_metrics')
    runs={label:load(p,i91.orientation,metrics,cfg['route']) for label,p in ps.items()}
    assert np.array_equal(runs['native']['log']['time_s'],runs['candidate']['log']['time_s'])
    planned=route.samples(cfg['route'])['xy_m'][::4]
    for label,r in runs.items():
        r['log']['planned_xy']=planned
        r['saved_native_up_error_deg']=i91.orientation(r['log']['qpos'],r['log']['qvel'],runs['native']['log']['reference_quat'])['native_up_error_deg']
    extent=np.concatenate([planned,*[r['log'][key][:,:2] for r in runs.values() for key in ['qpos','reference_xy']]])
    low,high=extent.min(axis=0),extent.max(axis=0);centre=.5*(low+high);span=max(.5,float(np.max(high-low)));bounds=(*[float(x) for x in [low[0]-.8,high[0]+.8,low[1]-.8,high[1]+.8]],)
    from spherical_wheel.gazebo.mars import MarsYard
    from spherical_wheel.gazebo.mars_compare import replay_plant
    from spherical_wheel import offroad_view as viewer
    import mujoco,yaml,imageio.v2 as imageio
    assert len({binding(p['config'])['sha256'] for p in ps.values()})==1
    config=yaml.safe_load(ps['native']['config'].read_text());yard=MarsYard();caminfo=dict(lookat=[float(centre[0]),float(centre[1]),float(yard.height(*centre)+.1)],azimuth=23.,elevation=-32.,distance=max(1.45,1.9*span),bounds_xy=[low,high]);camera=viewer._camera(caminfo['lookat'],23.,-32.,caminfo['distance'])
    def forbidden(*a,**k):raise AssertionError('Display attempted dynamics integration')
    video=stage/f'straight_native_vs_S_{args.kind}_{cfg["speed"]:g}x.mp4';schedule=[];selected=({0,200,206,210,350,450} if args.kind=='full' else {0,12,18,19,20,80})
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        plant=replay_plant(config,yard,bounds,stage/'scene');checks=geometry.robot_geometry_checks(models,plant.model,mujoco);option=mujoco.MjvOption();option.geomgroup[3:]=0
        with mujoco.Renderer(plant.model,height=RENDER_HEIGHT,width=PANEL_WIDTH) as renderer:
            with imageio.get_writer(video,fps=FPS,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
                for i,moment in enumerate(moments(args.kind)):
                    frame,panels=composite(float(moment),runs,plant,renderer,camera,option,viewer,trusted,args.kind);writer.append_data(frame);schedule.append(dict(frame=i,physical_time_s=float(moment),panels=panels))
                    if i in selected:imageio.imwrite(stage/f'pose_{moment:06.2f}s.jpg',frame,quality=95)
                    if i%50==0:print(json.dumps(dict(frame=i,time_s=float(moment))),flush=True)
    decoded=decode(video,stage,selected,args.kind)
    for name,expected in bindings.items():assert binding(ROOT/name)==expected
    assert json.loads(REGISTRATION.read_text())['source']==sources()
    save(stage/'display_schedule.json',schedule);save(stage/'metadata.json',dict(iteration='I-108',kind=args.kind,video=decoded,physical_window_s=cfg['window'],speed=cfg['speed'],fps=FPS,geometry_checks=checks,camera=caminfo,scope='Registeredfull/eventwindow experimentalcomparison; noacceptanceclaim; actualgoalstatuslabelled.'))
    save(stage/'artifact_manifest.json',dict(files={str(p.relative_to(stage)):binding(p) for p in sorted(stage.rglob('*')) if p.is_file() and 'scene' not in p.relative_to(stage).parts}));print(json.dumps(dict(output=str(stage),video=decoded)))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true');p.add_argument('--kind',choices=KINDS);p.add_argument('--native',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);args=p.parse_args()
    if args.register_only:preregister()
    else:
        if any(x is None for x in [args.kind,args.native,args.candidate,args.output]):p.error('kind/native/candidate/output required')
        run(args)
