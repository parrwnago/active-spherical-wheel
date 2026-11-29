"""I96 fixed-window two-panel recorded-pose display; no physical replay."""
from pathlib import Path
from datetime import datetime,timezone
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,os,shutil,sys
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
I94=ROOT/'results/gap_hold_probe_20261128/publication/render.py'
WIDTH,HEIGHT,PANEL_WIDTH,RENDER_HEIGHT=1600,1080,800,500
FPS,SPEED=20,1.
WINDOWS={'event':[100.5,106.5],'goal':[123.,133.]}
REGISTRATION=HERE/'registered_stage02/registration.json'
CASE='eight_p090_N'

def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);sys.modules[name]=m;spec.loader.exec_module(m);return m
legacy=module(I94,'_i96_unchanged_i94_display_helpers')
binding,save,source_index=legacy.binding,legacy.save,legacy.source_index

def moments(kind):
    lo,hi=WINDOWS[kind];return lo+np.arange(int(round((hi-lo)*FPS))+1)/FPS

def sources():
    paths=[Path(__file__).resolve(),I94,*legacy.dependencies(),ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
    return {str(p.relative_to(ROOT)):binding(p) for p in paths}

def preregister():
    out=REGISTRATION.parent;out.mkdir(parents=True,exist_ok=False)
    save(REGISTRATION,dict(iteration='I-96',utc=datetime.now(timezone.utc).isoformat(),source=sources(),new_outcomes_read=False,
        case=CASE,variants=['N','S'],physical_windows_s=WINDOWS,fps=FPS,speed=SPEED,
        frames={kind:len(moments(kind)) for kind in WINDOWS},
        selection='Fixed event100.5–106.5 and goal123–133; inclusive50ms exact logged poses. No outcome-selected cuts.',
        intervention='Isolated time-gated gain-branch causal probe101.8<=t<104.2, exact5msindices20360:20840; no retuning, default or adoption claim.',
        camera='One shared fixed world-up camera covering full actual/reference/planned route extents.',
        boundary='Recorded Gazebo/DART poses only; MuJoCo display only; dynamics integration forbidden.',
        scores='Actual own target and saved native target separate; physical pressure lastsolve; preceding held inputs; terminal133s newcommandUNHELD.',
        scope='Both original133s eight+.9 initialshaft/yaw158deg, then freeheading. Goal hold123–133. Preserve adverse outcomes.'))
    shutil.copy2(Path(__file__),out/'render.py');print(json.dumps(dict(registration=str(REGISTRATION),**binding(REGISTRATION))))

def paths(outer):
    inner=outer/'child/campaign/runs'/CASE
    return dict(outer=outer,precision=inner/'precision.npz',rollout=inner/'rollout.npz',provenance=inner/'provenance.json',config=inner/'source_snapshot/config/model.yaml',outcome=outer/'outcome.json',features=outer/'feature_rows.jsonl',manifest=outer/'artifact_manifest.json')

def inputs(args):
    assert json.loads(REGISTRATION.read_text())['source']==sources()
    ps={name:paths(p.resolve()) for name,p in [('native',args.native),('candidate',args.candidate)]}
    bindings={str(REGISTRATION.relative_to(ROOT)):binding(REGISTRATION)};models={};protocol=None
    for label,p in ps.items():
        manifest=json.loads(p['manifest'].read_text())['files'];outcome=json.loads(p['outcome'].read_text())
        assert outcome['iteration']=='I-96' and outcome['integrity_passed']
        assert outcome['physical_horizon_reached'] and abs(outcome['actual_end_s']-133.)<1e-8 and outcome['precision_rows']==26601 and not outcome['physical_failure'], 'Incomplete/adverse early-stop needs separate explicitly scoped media source; never imply full goal hold'
        assert outcome['job']['case_id']==CASE and outcome['job']['variant']==('N' if label=='native' else 'S')
        if label=='native':assert outcome['native_all79_exact']
        if protocol is None:protocol=outcome['protocol_sha256']
        assert outcome['protocol_sha256']==protocol
        for key in ['precision','rollout','provenance','config','outcome','features']:
            f=p[key];assert binding(f)==manifest[str(f.relative_to(p['outer']))];bindings[str(f.relative_to(ROOT))]=binding(f)
        bindings[str(p['manifest'].relative_to(ROOT))]=binding(p['manifest']);prov=json.loads(p['provenance'].read_text());models[label]={}
        for key in ['mirror_xml','physical_sdf']:
            f=Path(prov['models'][key]).resolve();assert f.is_relative_to(p['outer']) and binding(f)==manifest[str(f.relative_to(p['outer']))]
            models[label][key]=str(f);bindings[str(f.relative_to(ROOT))]=binding(f)
    yard=ROOT/'assets/gazebo/third_party/leo_simulator-ros2/leo_gz_worlds/models/marsyard2021_terrain'
    for f in [yard/'dem/marsyard_terrain_hm.tif',*[yard/'meshes'/f'{name}.obj' for name in ['lava','rocks_big','rocks_medium']]]:bindings[str(f.relative_to(ROOT))]=binding(f)
    stage=args.output.resolve();stage.mkdir(parents=True,exist_ok=False)
    save(stage/'registered_before_arrays.json',dict(iteration='I-96',utc=datetime.now(timezone.utc).isoformat(),source=sources(),inputs=bindings,models=models,kind=args.kind,frames=len(moments(args.kind)),physical_window_s=WINDOWS[args.kind],speed=SPEED))
    return stage,ps,models,bindings

def load(p,orientation,metrics,kind):
    names=dict(time_s='time_s',qpos='exact_qpos',qvel='exact_qvel',reference_xy='exact_reference_xy',reference_quat='exact_reference_quat',desired_velocity='exact_reference_velocity_m_s',true_load='truth_patch_loads_N',inferred_load='exact_estimated_support_loads_N',previous_input='exact_previous_applied')
    with np.load(p['precision'],allow_pickle=False) as z:log={k:z[v].copy() for k,v in names.items()}
    with np.load(p['rollout'],allow_pickle=False) as z:
        log['ground_height_m']=z['ground_height_m'].astype(float)
        for key in ['time_s','qpos','qvel','reference_xy']:assert np.array_equal(z[key],log[key].astype(z[key].dtype))
    assert len(log['time_s'])==26601 and abs(log['time_s'][-1]-133.)<1e-8
    wanted={source_index(log['time_s'],float(t)) for t in moments(kind)};features={};count=0
    with p['features'].open() as stream:
        for i,line in enumerate(stream):
            count=i+1
            if i in wanted:
                row=json.loads(line);assert abs(row['time_s']-log['time_s'][i])<1e-10;features[i]=row
    assert count==len(log['time_s']) and set(features)==wanted
    signals=orientation(log['qpos'],log['qvel'],log['reference_quat']);path=metrics.legacy.geometric_polyline('eight',4097)
    return dict(log=log,features=features,signals=signals,path_error_m=metrics.legacy.polyline_distance(log['qpos'][:,:2],path))

def composite(moment,runs,plant,renderer,camera,option,viewer,trusted,kind):
    from PIL import Image,ImageDraw
    frame=Image.new('RGB',(WIDTH,HEIGHT),(13,21,31));draw=ImageDraw.Draw(frame)
    draw.text((20,10),f'I-96 | eight | shaft start +0.9 rad | shared physical t={moment:06.2f} s | 1x | '+('GOAL HOLD' if kind=='goal' else 'ISOLATED EVENT'),font=trusted.font(25),fill='white')
    draw.text((20,47),'Recorded Gazebo/DART | original 133 s route, yaw 158 deg then free | gain-only time gate [101.8,104.2) s | EXPERIMENTAL',font=trusted.font(17),fill=(190,205,220))
    schedule=[]
    for col,(label,run) in enumerate(runs.items()):
        log,sig=run['log'],run['signals'];i=source_index(log['time_s'],moment);row=run['features'][i];feat=row['feature'];left=col*PANEL_WIDTH
        frame.paste(Image.fromarray(viewer._draw(plant,renderer,log,i,camera,option,True)),(left,84));draw=ImageDraw.Draw(frame)
        draw.rectangle((left,84,left+PANEL_WIDTH-1,119),fill=(15,24,34));draw.text((left+13,87),'Original native baseline' if label=='native' else 'S: shell gain branch causal probe',font=trusted.font(23),fill='white')
        truth=log['true_load'][i];inferred=log['inferred_load'][i]
        if label=='native':special='Gain probe: OFF (original native lookup)';gain='Gain: native loaded-family scheduling'
        else:
            native=np.asarray(feat['raw_native_gain']);used=np.asarray(feat['used_gain']);lever=np.cos(feat['shaft_rad'])
            special=f'Probe window: {feat["active_window"]} | K changed: {feat["gain_changed"]} | touching: {feat["touching"]}'
            gain=f'Roll coefficient native / used: {lever*(native[1,3]+native[2,3]):+.3f} / {lever*(used[1,3]+used[2,3]):+.3f}'
        lines=[f'Timed / path / goal error: {1000*np.linalg.norm(log["qpos"][i,:2]-log["reference_xy"][i]):6.1f} / {1000*run["path_error_m"][i]:6.1f} / {1000*np.linalg.norm(log["qpos"][i,:2]-log["planned_xy"][-1]):6.1f} mm',
            f'XY speed / desired: {1000*np.linalg.norm(log["qvel"][i,:2]):6.2f} / {1000*np.linalg.norm(log["desired_velocity"][i]):6.2f} mm/s',
            f'Physical shell A / B pressure: {truth[0]:6.2f} / {truth[1]:6.2f} N',
            f'Physical belt A / B pressure: {truth[2]:6.2f} / {truth[3]:6.2f} N',
            f'Inferred shell A / B: {inferred[0]:6.2f} / {inferred[1]:6.2f} N | belt A / B: {inferred[2]:5.2f} / {inferred[3]:5.2f} N',special,gain,
            f'Body tilt / own up error: {sig["tilt_deg"][i]:5.2f} / {sig["native_up_error_deg"][i]:5.2f} deg',
            f'Up error to saved native target: {run["saved_native_up_error_deg"][i]:5.2f} deg | shaft: {log["qpos"][i,7]:+.3f} rad',
            f'Total platform angular speed: {sig["total_angular_deg_s"][i]:6.2f} deg/s',
            'Preceding motor torques: '+', '.join(f'{v:+.3f}' for v in log['previous_input'][i,:3])+' Nm',
            'Preceding belt speeds: '+', '.join(f'{v:+.3f}' for v in log['previous_input'][i,3:])+' m/s']
        for j,line in enumerate(lines):draw.text((left+13,594+j*27),line,font=trusted.font(16),fill=(230,235,241))
        terminal=i==len(log['time_s'])-1
        draw.text((left+13,930),'Terminal state: emitted command UNHELD; no later physics.' if terminal else 'New command is computed at this state and acts afterward.',font=trusted.font(16),fill=(224,183,110))
        if col:draw.line((left,84,left,964),fill=(81,94,105),width=2)
        schedule.append(dict(panel=label,source_row=i,physical_time_s=moment,recorded_pose_time_s=float(log['time_s'][i]),terminal_new_command_unheld=terminal))
    draw.text((20,980),'Orange: shared planned path / current target | Cyan: recorded wheel-centre trail | fixed shared world-up camera',font=trusted.font(20),fill=(236,190,114))
    draw.text((20,1017),'Pressure: last solve, not 5 ms average. Same reference rule, observer, load weights, feedforward and limits; only declared K lookup differs.',font=trusted.font(16),fill=(186,199,211))
    draw.text((20,1050),'MuJoCo display only; no dynamics. Fixed windows registered before outcomes. Isolated causal probe; no acceptance/default claim.',font=trusted.font(17),fill=(166,180,193))
    return np.asarray(frame),schedule

def decode(video,stage,kind,selected):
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
    stage,ps,models,bindings=inputs(args)
    i91=module(legacy.I91,'_i96_display_orientation');trusted=module(legacy.TRUSTED,'_i96_trusted_display');geometry=module(legacy.GEOMETRY,'_i96_robot_geometry');route=module(legacy.ROUTE,'_i96_original_route');metrics=module(ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py','_i96_display_metrics')
    runs={label:load(p,i91.orientation,metrics,args.kind) for label,p in ps.items()};assert np.array_equal(runs['native']['log']['time_s'],runs['candidate']['log']['time_s'])
    planned=route.samples('eight')['xy_m'][::4]
    for label,r in runs.items():
        r['log']['planned_xy']=planned;r['saved_native_up_error_deg']=i91.orientation(r['log']['qpos'],r['log']['qvel'],runs['native']['log']['reference_quat'])['native_up_error_deg']
    extent=np.concatenate([planned,*[r['log'][key][:,:2] for r in runs.values() for key in ['qpos','reference_xy']]])
    low,high=extent.min(axis=0),extent.max(axis=0);centre=.5*(low+high);span=max(.5,float(np.max(high-low)));bounds=tuple(float(x) for x in [low[0]-.8,high[0]+.8,low[1]-.8,high[1]+.8])
    from spherical_wheel.gazebo.mars import MarsYard
    from spherical_wheel.gazebo.mars_compare import replay_plant
    from spherical_wheel import offroad_view as viewer
    import mujoco,yaml,imageio.v2 as imageio
    assert len({binding(p['config'])['sha256'] for p in ps.values()})==1
    config=yaml.safe_load(ps['native']['config'].read_text());yard=MarsYard();caminfo=dict(lookat=[float(centre[0]),float(centre[1]),float(yard.height(*centre)+.1)],azimuth=23.,elevation=-32.,distance=max(1.45,1.9*span),bounds_xy=[low,high]);camera=viewer._camera(caminfo['lookat'],23.,-32.,caminfo['distance'])
    def forbidden(*a,**k):raise AssertionError('Display attempted dynamics integration')
    video=stage/f'eight_native_vs_S_{args.kind}_1x.mp4';schedule=[];n=len(moments(args.kind));selected={0,n//2,n-1}
    if args.kind=='event':selected.update([26,74]) #101.8 and104.2 exact predeclared boundaries
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        plant=replay_plant(config,yard,bounds,stage/'scene');checks=geometry.robot_geometry_checks(models,plant.model,mujoco);option=mujoco.MjvOption();option.geomgroup[3:]=0
        with mujoco.Renderer(plant.model,height=RENDER_HEIGHT,width=PANEL_WIDTH) as renderer:
            with imageio.get_writer(video,fps=FPS,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
                for i,moment in enumerate(moments(args.kind)):
                    frame,panels=composite(float(moment),runs,plant,renderer,camera,option,viewer,trusted,args.kind);writer.append_data(frame);schedule.append(dict(frame=i,physical_time_s=float(moment),panels=panels))
                    if i in selected:imageio.imwrite(stage/f'pose_{moment:06.2f}s.jpg',frame,quality=95)
                    if i%50==0:print(json.dumps(dict(frame=i,time_s=float(moment))),flush=True)
    decoded=decode(video,stage,args.kind,selected)
    for name,expected in bindings.items():assert binding(ROOT/name)==expected
    assert json.loads(REGISTRATION.read_text())['source']==sources()
    save(stage/'display_schedule.json',schedule);save(stage/'metadata.json',dict(iteration='I-96',kind=args.kind,video=decoded,physical_window_s=WINDOWS[args.kind],speed=SPEED,fps=FPS,geometry_checks=checks,camera=caminfo,scope='Registered fixed-window experimentalcomparison; nocontrolleracceptanceclaim.'))
    save(stage/'artifact_manifest.json',dict(files={str(p.relative_to(stage)):binding(p) for p in sorted(stage.rglob('*')) if p.is_file() and 'scene' not in p.relative_to(stage).parts}));print(json.dumps(dict(output=str(stage),video=decoded)))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true');p.add_argument('--kind',choices=WINDOWS);p.add_argument('--native',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);args=p.parse_args()
    if args.register_only:preregister()
    else:
        if any(x is None for x in [args.kind,args.native,args.candidate,args.output]):p.error('kind/native/candidate/output required')
        run(args)
