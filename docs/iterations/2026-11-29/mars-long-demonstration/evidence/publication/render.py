"""I114 full-native-geometry poster tour: one3Dview plus north-up map inset."""
from pathlib import Path
from unittest.mock import patch
import argparse,json,os,sys
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'evaluation'))
sys.path.insert(0,str(HERE))
import common as io
from layout import MapCanvas,camera_azimuth,landmarks_for_line
BASE,ROOT=io.BASE,io.ROOT
REG=HERE/'registered_stage01/registration.json'
WIDTH,HEIGHT,GLW,GLH=2160,1080,1560,810
helper=io.module(ROOT/'results/baseline_demonstration_suite_20261129/publication/render.py','i114_exact_native_display_helpers')

def register():
    io.snapshot(REG,io.registered_sources(),
        'Poster2x movie at10fps/200ms physicalsampling: actualrobotfollowing3Dview and fullnative47mnorthupmap. NativephysicalDEM/featuregeometry; MuJoCo displayonly. Cameraorientation usespredeclaredsceniclandmarkbearing atactualposition, withnearestplannedtangentfallback within.5m,2s smoothing/15deg/sratecap; neverbodyyaw orrobotheadingcontrol. Everyactualrecording retained; fixedfailure/unavailablecards, staticselectednormalwindows. No outcome/casearrays read before registration.',inputs=io.consumer_inputs())

def frame_indices(terminal,product,plan):
    if product=='full':
        rows=np.arange(0,terminal+1,40,dtype=int)
        if rows[-1]!=terminal:rows=np.r_[rows,terminal]
        return rows,2.,10
    if product=='goal':
        end=round(plan['physical_end_s']/.005)
        return np.arange(end-2000,end+1,10,dtype=int),1.,20
    start,end=plan['section_windows_s'][product]
    begin,last=round(start/.005),round(end/.005)
    assert abs(begin*.005-start)<1e-8 and abs(last*.005-end)<1e-8 and (last-begin)%10==0
    return np.arange(begin,last+1,10,dtype=int),1.,20

def draw_scene(plant,renderer,run,row,camera,option,viewer,plan,product):
    import mujoco
    q=run['qpos'][row]
    camera.lookat[:]=q[:3]+[0.,0.,.12]
    camera.azimuth=float(run['camera_azimuth'][row])
    camera.distance=plan['camera_full_distance_m'] if product=='full' else plan['camera_detail_distance_m']
    camera.elevation=plan['camera_full_elevation_deg'] if product=='full' else plan['camera_detail_elevation_deg']
    plant.data.qpos[:]=q;plant.data.qvel[:]=0.;plant._forward()
    renderer.update_scene(plant.data,camera=camera,scene_option=option)
    renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=True
    for a,b in zip(run['planned_xyz'][:-1],run['planned_xyz'][1:]):
        viewer._line(renderer.scene,a,b,np.array([1.,.62,.2,.8]),2.)
    stride=max(1,row//700);rows=np.arange(0,row+1,stride)
    if rows[-1]!=row:rows=np.r_[rows,row]
    trail=np.c_[run['qpos'][rows,:2],run['height'][rows]+.006]
    for a,b in zip(trail[:-1],trail[1:]):
        viewer._line(renderer.scene,a,b,np.array([.1,.85,.95,1.]),3.)
    x,y=run['precision']['exact_reference_xy'][row]
    viewer._marker(renderer.scene,[x,y,plant.terrain.height(float(x),float(y))+.015],np.array([1.,.62,.2,1.]))
    return renderer.render()

def compose(pixels,row,run,map_canvas,fixture,path,product,speed,verdict):
    from PIL import Image,ImageDraw
    frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame)
    t=float(run['time'][row]);q=run['qpos'][row];s,p=run['signals'],run['precision']
    part='START' if t<path.start_s else 'MOTION' if t<path.planned_stop_s else 'GOAL HOLD'
    draw.text((18,10),f'I-114 | native baseline Mars scenic tour | physical t={t:08.2f}s | {speed:g}x | {part}',font=helper.old.textfont(28),fill='white')
    draw.text((18,48),f'LQR + momentum observer + inferred-contact feedforward +120ms preparation | {len(path.waypoints)-2} planned corner stops | robot yaw remains free',font=helper.old.textfont(21),fill=(192,208,223))
    frame.paste(Image.fromarray(pixels),(0,90))
    frame.paste(map_canvas.frame(run['qpos'][:,:2],row),(1570,110))
    draw.text((1580,82),'NORTH-UP NATIVE ELEVATION OVERVIEW',font=helper.old.textfont(18),fill='white')
    section=fixture.section_at(path,t)
    text=[f'Planned section {section["index"]+1}:',section['label'],f'Planned arc: {section["distance_m"]:.1f} / {path.length_m:.1f}m',
          f'Goal distance: {s["goal_distance_m"][row]*1000:.1f}mm',f'XY speed: {s["xy_speed_m_s"][row]*1000:.1f}mm/s',
          f'Full angular speed: {s["total_angular_speed_rad_s"][row]*180/np.pi:.2f}deg/s',f'Application screen: {verdict}']
    for i,line in enumerate(text):draw.text((1580,710+26*i),line,font=helper.old.textfont(18),fill=(232,238,242))
    support=lambda loads: ['shell A/rim','shell B/rim','belt A','belt B'][int(np.argmax(loads))] if sum(loads)>.001 else 'none'
    lines=[f'Timed / nearest route error: {s["timed_error_m"][row]*1000:.1f} / {s["geometric_error_m"][row]*1000:.1f}mm   |   Phase-local cross / along: {s["signed_cross_m"][row]*1000:+.1f} / {s["signed_along_clock_m"][row]*1000:+.1f}mm',
           f'Body tilt / target error: {s["absolute_tilt_deg"][row]:.2f} / {s["native_up_error_deg"][row]:.2f}deg   |   Last-solve actual / inferred support: {support(p["truth_patch_loads_N"][row])} / {support(p["exact_estimated_support_loads_N"][row])}',
           f'Belt A request / applied: {p["exact_requested"][row,3]:+.3f} / {p["exact_applied"][row,3]:+.3f}m/s   |   Belt B: {p["exact_requested"][row,4]:+.3f} / {p["exact_applied"][row,4]:+.3f}m/s   |   Shaft start -1rad, operating cap .60m/s']
    for i,line in enumerate(lines):draw.text((18,918+29*i),line,font=helper.old.textfont(20),fill=(232,238,242))
    draw.text((18,1014),'Orange: planned path/target | cyan: actual trail. Map regions describe planned terrain, not verified loaded features. Camera orbit is display-only.',font=helper.old.textfont(18),fill=(235,192,115))
    draw.text((18,1046),'Exact Gazebo/DART poses + original native meshes; no display dynamics. Final2s: goal≤20mm, XY≤20mm/s, target≤2°, tilt≤15°, full angular≤2.865°/s.',font=helper.old.textfont(17),fill=(171,190,205))
    return np.asarray(frame)

def endcard(run,map_canvas,definitions,verdict,product,available):
    from PIL import Image,ImageDraw
    frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame)
    complete=run['outcome']['physical_horizon_reached']
    title='END OF RECORDED ATTEMPT' if available else 'REQUESTED WINDOW WAS NOT RECORDED'
    draw.text((70,60),title,font=helper.old.textfont(40),fill='white')
    lines=[f'I-114 native baseline | {product}',f'Recorded physical time: 0 to {run["time"][-1]:.3f}s; planned stop {definitions["end_s"]:.3f}s',
           f'Full physical horizon reached: {complete} | All12 application checks: {verdict}',
           f'Physical failure: {run["outcome"].get("physical_failure")}',
           'The complete actual attempt is retained, including planned corner stops. No continuation is invented.',
           'Planned regions and native features are not proof of actual loaded-feature contact.',
           'Orange: full planned route | cyan: all recorded actual positions.']
    for i,line in enumerate(lines):draw.text((70,180+58*i),line,font=helper.old.textfont(26),fill=(192,208,223))
    frame.paste(map_canvas.frame(run['qpos'][:,:2],len(run['time'])-1),(1500,160))
    return np.asarray(frame)

def render(a):
    import mujoco,imageio.v2 as imageio,imageio_ffmpeg
    from PIL import Image
    from spherical_wheel import offroad_view as viewer
    io.verify(REG)
    plan=json.loads((HERE/'plan.json').read_text());d=json.loads((BASE/'evaluation/definitions.json').read_text())
    case,out=a.case.resolve(),a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    paths=io.input_files(case)+[a.report.resolve(),a.report.with_name('signals.npz').resolve(),a.report.with_name('section_projection.npz').resolve()]
    ground=json.loads((case/'ground_verification_before_episode.json').read_text());physical=Path(ground['world_info']['dem_mesh']);paths.append(physical)
    io.save(out/'registered_before_arrays.json',dict(iteration='I-114',registration=io.bind(REG),inputs={str(path.relative_to(ROOT)):io.bind(path) for path in paths},product=a.product,scope='OneGLview plus native-map inset, entireactualrecording/fixedendcards, no dynamics or favorable outcome crop.'))
    fixture=io.module(BASE/'fixture/terrain_route.py','i114_display_frozen_fixture');path=fixture.make_route('long','mars');terrain=fixture.make_terrain('mars')
    fixture.verify_generated_world('mars',ground['world_info'])
    p=io.arrays(case/'precision.npz',keys=['time_s','exact_qpos','exact_reference_xy','truth_patch_loads_N','exact_estimated_support_loads_N','exact_requested','exact_applied'])
    roll=io.arrays(case/'rollout.npz',keys=['ground_height_m']);s=io.arrays(a.report.with_name('signals.npz'));projection=io.arrays(a.report.with_name('section_projection.npz'),keys=['nearest_segment'])
    report=json.loads(a.report.read_text());outcome=json.loads((case/'outcome.json').read_text());verdict='PASS' if report['performance_passed'] else 'LIMITATIONS'
    config=json.loads((case/'workspace/gazebo/mirror/model_config.json').read_text())
    oldfixture=helper.module(helper.FIXTURE,'i114_exact_original_mesh_reader')
    bounds=tuple(plan['physical_display_bounds_xy_m'])
    plant,geometry=helper.scene(config,'mars',terrain,physical,bounds,out/'scene',oldfixture)
    plant.model.vis.global_.offwidth=max(GLW,plant.model.vis.global_.offwidth);plant.model.vis.global_.offheight=max(GLH,plant.model.vis.global_.offheight)
    geometry['robot_geometry']=helper.module(ROOT/'results/path_progress_governor_20261128/publication/render.py','i114_display_robot_checks').robot_geometry_checks({'mars':{'mirror_xml':str(case/'workspace/gazebo/mirror/model.xml')}},plant.model,mujoco)
    option=mujoco.MjvOption();option.geomgroup[3:]=0
    camera=viewer._camera([0,0,0],0,plan['camera_full_elevation_deg'],plan['camera_full_distance_m'])
    renderer=mujoco.Renderer(plant.model,width=GLW,height=GLH)
    map_canvas=MapCanvas(terrain,s['path_xy'])
    displayline=s['path_xy'][::max(1,int(np.ceil(len(s['path_xy'])/1600)))]
    if not np.array_equal(displayline[-1],s['path_xy'][-1]):displayline=np.vstack([displayline,s['path_xy'][-1]])
    planned=np.asarray([[x,y,terrain.height(float(x),float(y))+.01] for x,y in displayline])
    run=dict(time=p['time_s'],qpos=p['exact_qpos'],height=roll['ground_height_m'],planned_xyz=planned,signals=s,precision=p,outcome=outcome,
             camera_azimuth=camera_azimuth(s['path_xy'],projection['nearest_segment'],offset_deg=plan['camera_path_offset_deg'],tau_s=2.,max_rate_deg_s=15.,actual_xy=p['exact_qpos'][:,:2],landmark_by_vertex=landmarks_for_line(s['path_xy'],plan['scenic_landmarks'])))
    requested,speed,fps=frame_indices(len(p['time_s'])-1,a.product,plan)
    rows=requested[requested<len(p['time_s'])]
    partial=len(rows)<len(requested)
    if len(rows) and partial and rows[-1]!=len(p['time_s'])-1:rows=np.r_[rows,len(p['time_s'])-1]
    card_frames=round((5. if a.product=='full' else 3. if partial or not len(rows) else 0.)*fps)
    frames=len(rows)+card_frames
    selected={0,max(0,len(rows)-1),max(0,len(rows)//4),max(0,len(rows)//2),max(0,3*len(rows)//4),frames-1}
    video=out/f'mars_long_{a.product}_{speed:g}x.mp4';schedule=[]
    def forbidden(*args,**kwargs):raise AssertionError('Display attempted dynamics integration')
    try:
        with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
            with imageio.get_writer(video,fps=fps,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
                for i,row in enumerate(rows):
                    pixels=draw_scene(plant,renderer,run,int(row),camera,option,viewer,plan,a.product)
                    frame=compose(pixels,int(row),run,map_canvas,fixture,path,a.product,speed,verdict)
                    writer.append_data(frame);schedule.append(dict(frame=i,source_row=int(row),physical_time_s=float(run['time'][row]),card=False,terminal_new_command_unheld=row==len(run['time'])-1))
                    if i in selected:imageio.imwrite(out/f'pose_{i:05d}_{run["time"][row]:08.2f}s.jpg',frame,quality=95)
                    if i%100==0:print(json.dumps(dict(frame=i,physical_time_s=float(run['time'][row]))),flush=True)
                card=endcard(run,map_canvas,d,verdict,a.product,bool(len(rows)))
                for j in range(card_frames):
                    i=len(rows)+j;writer.append_data(card);schedule.append(dict(frame=i,source_row=None,physical_time_s=None,card=True,qualification='Recording-ended/unavailable card, not continued dynamics.'))
                    if i in selected:imageio.imwrite(out/f'card_{i:05d}.jpg',card,quality=95)
    finally:renderer.close()
    stream=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(stream);count=0
    for i,pixels in enumerate(stream):
        count=i+1
        if i in selected:Image.frombytes('RGB',meta['size'],pixels).save(out/f'decoded_{i:05d}.jpg',quality=95)
    assert count==frames and meta['size']==(WIDTH,HEIGHT) and meta['fps']==fps
    io.verify(REG)
    for name,expected in json.loads((out/'registered_before_arrays.json').read_text())['inputs'].items():assert io.bind(ROOT/name)==expected,name
    io.save(out/'display_schedule.json',schedule)
    io.save(out/'metadata.json',dict(iteration='I-114',video=dict(**io.bind(video),frames=count,all_frames_decoded=True,fps=fps,dimensions=meta['size'],duration_s=meta['duration']),product=a.product,speed=speed,recorded_pose_frames=len(rows),endcard_frames=card_frames,requested_window_partially_unavailable=partial,requested_source_rows=[int(requested[0]),int(requested[-1])],actual_record_end_s=float(run['time'][-1]),geometry=geometry,plan=plan,
        camera='View-only fixedregional sceniclandmark bearing atactualXY/nearest-route section, tangentfallback within.5m, unwrapped2s smoothing/15deg/sratecap, actualbodypositionfollowing, no robotyaw control.',terrain_thumbnail='NativeDEMheight raster colour/scaling for northupthumbnail; originalfeatureXYprojections. Physical3Dterrain sourcefaces/vertices unchanged.',no_dynamics_stepping=True))
    io.save(out/'artifact_manifest.json',{str(path.relative_to(out)):io.bind(path) for path in out.rglob('*') if path.is_file() and 'scene' not in path.parts})
    print(str(video))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--register',action='store_true');parser.add_argument('--case',type=Path);parser.add_argument('--report',type=Path);parser.add_argument('--product',default='full');parser.add_argument('--output',type=Path)
    a=parser.parse_args();register() if a.register else render(a)
