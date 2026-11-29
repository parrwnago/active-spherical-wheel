"""I111 fixed three-panel recorded-pose comparisons; immutable I109 mesh renderer reused."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,os,shutil,sys
from unittest.mock import patch
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;OLD=ROOT/'results/simple_terrain_handoff_20261129/publication/render.py';REG=HERE/'registered_stage01/registration.json';WIDTH,HEIGHT,PW,RH=2160,1080,720,450;ARMS=['N','C','P']
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
old=module(OLD,'i111_exact_physical_mesh_display');bind,write=old.bind,old.write
PRODUCTS=dict(full=dict(start=0.,end=32.5,speed=2.,step=.1),focus=dict(start=5.,end=13.,speed=1.,step=.05))
def sources():
 files=[Path(__file__),HERE/'media_plan.json',OLD,old.FIXTURE,old.BASE/'fixture/settings.json',ROOT/'src/spherical_wheel/offroad_view.py',ROOT/'src/spherical_wheel/offroad.py',ROOT/'results/path_progress_governor_20261128/publication/render.py',ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py']
 return {str(p.relative_to(ROOT)):bind(p) for p in files}
def register():
 REG.parent.mkdir(exist_ok=False);write(REG,dict(iteration='I-111',sources=sources(),products=PRODUCTS,fps=20,panels=ARMS,boundary='Recordedposesonly; no dynamics. Exact physical mesh top inherited; hidden analytic heightfield; belowground display skirt. Fixedwindowswithcensoredarmsblank, no inventedorfrozencontinuation.',numeric_arrays_opened=False));shutil.copy2(Path(__file__),REG.parent/'render.py')
def compose(clock,runs,plant,renderer,camera,option,viewer,orient,speed):
 from PIL import Image,ImageDraw
 frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame);draw.text((16,10),f'I-111 | bank | physical t={clock:05.2f}s | {speed:g}x | phase −1 rad, yaw0/free',font=old.textfont(27),fill='white');draw.text((16,48),'Recorded Gazebo/DART | N: native | C: observer tilt shaping + coordinated rates | P: C + bounded future−current map contrast',font=old.textfont(20),fill=(195,210,225));schedule=[]
 for col,arm in enumerate(ARMS):
  run=runs[arm];p=run['p'];end=float(p['time_s'][-1]);left=col*PW;draw.text((left+12,83),{'N':'N: unchanged baseline','C':'C: current observer, no map','P':'P: C + ideal map contrast'}[arm],font=old.textfont(23),fill='white')
  if clock>end+1e-8:
   draw.rectangle((left,116,left+PW-1,116+RH),fill=(28,22,25));draw.text((left+20,290),'NO RECORDED POSE AT THIS TIME',font=old.textfont(21),fill=(245,177,155));draw.text((left+20,330),f'Recording ended {end:.3f}s',font=old.textfont(19),fill='white');schedule.append(dict(arm=arm,time_s=clock,censored=True,source_row=None));continue
  i=int(round(clock/.005));assert i<len(p['time_s']) and abs(p['time_s'][i]-clock)<1e-8;frame.paste(Image.fromarray(old.draw_pose(plant,renderer,run['log'],i,camera,option,viewer)),(left,116));orientation=orient(p['exact_qpos'][i:i+1],p['exact_qvel'][i:i+1],p['exact_reference_quat'][i:i+1]);actual=p['truth_patch_loads_N'][i];est=p['exact_estimated_support_loads_N'][i];family=['shell A/rim','shell B/rim','belt A','belt B'];act=family[int(np.argmax(actual))] if sum(actual)>.001 else 'none';inf=family[int(np.argmax(est))] if sum(est)>.001 else 'none';u=p['exact_applied'][i];r=p['exact_requested'][i]
  rawquat=np.asarray(run['features'][i]['raw_native_reference_quat'],float);raworient=orient(p['exact_qpos'][i:i+1],p['exact_qvel'][i:i+1],rawquat[None,:])
  lines=[f'X(m) / cross Y(mm): {p["exact_qpos"][i,0]:+.3f} / {p["exact_qpos"][i,1]*1000:+.1f}',f'Nominal path error: {np.linalg.norm(p["exact_qpos"][i,:2]-p["exact_reference_xy"][i])*1000:.1f}mm',f'XY speed: {np.linalg.norm(p["exact_qvel"][i,:2])*1000:.1f}mm/s',f'Actual support / inferred: {act} / {inf}',f'Physical belt A/B load: {actual[2]:.2f} / {actual[3]:.2f}N',f'Belt A req / applied: {r[3]:+.3f} / {u[3]:+.3f}m/s',f'Belt B req / applied: {r[4]:+.3f} / {u[4]:+.3f}m/s',f'Absolute tilt / used target error: {orientation["tilt_deg"][0]:.2f} / {orientation["native_up_error_deg"][0]:.2f}deg',f'Raw-current-native target error: {raworient["native_up_error_deg"][0]:.2f}deg',f'Full angular speed: {orientation["total_angular_deg_s"][0]:.2f}deg/s',('Terrain query: none (native)' if arm=='N' else ('No ideal terrain query' if arm=='C' else 'Map contrast: +0.5s lead, ≤2deg'))]
  for j,line in enumerate(lines):draw.text((left+12,590+j*27),line,font=old.textfont(18),fill=(230,235,240))
  terminal=i==len(p['time_s'])-1;draw.text((left+12,905),'Terminal new command UNHELD' if terminal else 'State precedes new command; pressure is last solve',font=old.textfont(17),fill=(225,185,115));schedule.append(dict(arm=arm,time_s=clock,censored=False,source_row=i,recorded_pose_s=float(p['time_s'][i]),terminal_unheld=terminal))
  if col:draw.line((left,80,left,950),fill=(85,100,110),width=2)
 draw.text((16,970),'Orange: nominal straight path/target | cyan: actual trail | same physical terrain and shared world-up camera',font=old.textfont(21),fill=(236,190,114));draw.text((16,1010),'Only P uses ideal map contrast; C has no terrain query. No depth sensor/SLAM; analytic map differs slightly from physical facets.',font=old.textfont(20),fill=(195,210,225));draw.text((16,1045),'Spatial markers a/b/c/d are not contact-onset times. Existing hemisphere seam retained. Display only; no dynamics.',font=old.textfont(18),fill=(172,190,205));return np.asarray(frame),schedule

def run(a):
 import imageio.v2 as imageio
 import imageio_ffmpeg,mujoco
 from PIL import Image
 from spherical_wheel import offroad_view as viewer
 reg=json.loads(REG.read_text());assert reg['sources']==sources();spec=PRODUCTS[a.product];times=np.arange(round((spec['end']-spec['start'])/spec['step'])+1)*spec['step']+spec['start'];selected_times=[0.,1.,5.,6.,7.,8.7,10.5,13.,22.5,30.5,32.5];selected={int(round((x-spec['start'])/spec['step'])) for x in selected_times if spec['start']<=x<=spec['end']};out=a.output.resolve();out.mkdir(exist_ok=False);paths={arm:old.paths(a.campaign.resolve()/('bank_'+arm)) for arm in ARMS};bindings={};models={};meshes={}
 for arm,ps in paths.items():
  for p in ps.values():assert p.exists(),p;bindings[str(p.relative_to(ROOT))]=bind(p)
  g=json.loads(ps['ground'].read_text());mesh=Path(g['world_info']['mesh']);assert bind(mesh)['sha256']==g['actual_mesh_sha256'];meshes[arm]=mesh;bindings[str(mesh.relative_to(ROOT))]=bind(mesh);outer=ps['precision'].parent;config=outer/'workspace/gazebo/mirror/model_config.json';assert config.exists();models[arm]=dict(config=config,mirror_xml=str(outer/'workspace/gazebo/mirror/model.xml'));bindings[str(config.relative_to(ROOT))]=bind(config)
 assert all(bind(meshes[arm])==bind(meshes['N']) and bind(models[arm]['config'])==bind(models['N']['config']) for arm in ARMS)
 write(out/'registered_before_arrays.json',dict(registration=bind(REG),sources=sources(),inputs=bindings,product=spec,frames=len(times),scope=reg['boundary']))
 runs={arm:old.load(ps) for arm,ps in paths.items()};fixture=module(old.FIXTURE,'i111_display_fixed_fixture');terrain=fixture.make_terrain('bank');allxy=np.vstack([[[0.,0.],[1.2,0.]],*[r['p']['exact_qpos'][:,:2] for r in runs.values()]]);lo,hi=allxy.min(axis=0),allxy.max(axis=0);lookat=np.r_[.5*(lo+hi),terrain.height(float((lo[0]+hi[0])/2),float((lo[1]+hi[1])/2))];distance=max(2.6,1.8*float(np.max(hi-lo)));camera=viewer._camera(lookat,90.,-28.,distance);config=json.loads(models['N']['config'].read_text());orient=module(ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py','i111_orientation').orientation
 def forbidden(*args,**kwargs):raise AssertionError('Display attempted dynamics')
 with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
  plant,meshproof=old.replay_plant(config,terrain,meshes['N'],fixture,out/'scene');geometry=module(ROOT/'results/path_progress_governor_20261128/publication/render.py','i111_display_geometry');robotproof=geometry.robot_geometry_checks(models,plant.model,mujoco);option=mujoco.MjvOption();option.geomgroup[3:]=0;schedule=[];video=out/f'bank_N_C_P_{a.product}_{spec["speed"]:g}x.mp4'
  with mujoco.Renderer(plant.model,height=RH,width=PW) as renderer:
   with imageio.get_writer(video,fps=20,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
    for i,clock in enumerate(times):
     frame,panels=compose(float(clock),runs,plant,renderer,camera,option,viewer,orient,spec['speed']);writer.append_data(frame);schedule.append(dict(frame=i,time_s=float(clock),panels=panels))
     if i in selected:imageio.imwrite(out/f'pose_{clock:06.2f}s.jpg',frame,quality=95)
     if i%50==0:print(json.dumps(dict(frame=i,time_s=float(clock))),flush=True)
 reader=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(reader);count=0
 for i,data in enumerate(reader):
  count=i+1
  if i in selected:Image.frombytes('RGB',meta['size'],data).save(out/f'decoded_{i:04d}_{times[i]:06.2f}s.jpg',quality=95)
 assert count==len(times) and meta['size']==(WIDTH,HEIGHT) and meta['fps']==20;assert sources()==reg['sources']
 for name,value in bindings.items():assert bind(ROOT/name)==value,name
 write(out/'display_schedule.json',schedule);write(out/'metadata.json',dict(video=dict(**bind(video),frames=count,all_frames_decoded=True,dimensions=meta['size'],fps=meta['fps'],duration_s=meta['duration']),mesh_top_parity=meshproof,robot_geometry=robotproof,camera=dict(lookat=lookat,distance=distance,azimuth=90,elevation=-28),scope=reg['boundary']));write(out/'artifact_manifest.json',{str(p.relative_to(out)):bind(p) for p in out.rglob('*') if p.is_file() and 'scene' not in p.parts});print(video)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--product',choices=PRODUCTS);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
