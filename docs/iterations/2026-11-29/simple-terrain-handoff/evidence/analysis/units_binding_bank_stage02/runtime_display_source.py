"""I109 fixed-window comparison, exact physical terrain tops, no dynamics replay."""
from pathlib import Path
from datetime import datetime,timezone
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,os,shutil,sys,xml.etree.ElementTree as ET
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;FIXTURE=BASE/'fixture/terrain_route.py';REG=HERE/'registered_stage01/registration.json'
WIDTH,HEIGHT,PANEL_WIDTH,RENDER_HEIGHT=1600,1080,800,500
FPS,SPEED,END=20,2.,32.5
TIMES=np.arange(326)*.1
SELECTED={0,10,60,100,150,200,225,250,305,325}
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def write(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def sources():
 files=[Path(__file__),HERE/'profile_plan.json',FIXTURE,BASE/'fixture/settings.json',ROOT/'src/spherical_wheel/offroad_view.py',ROOT/'src/spherical_wheel/offroad.py',ROOT/'results/gap_hold_probe_20261128/publication/render.py',ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py',ROOT/'results/path_progress_governor_20261128/publication/render.py']
 return {str(p.relative_to(ROOT)):bind(p) for p in files}
def register():
 REG.parent.mkdir(parents=True,exist_ok=False);write(REG,dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),sources=sources(),maps=['flat','ramp','bank'],planned_physical_window_s=[0.,32.5],fps=FPS,speed=SPEED,frames_per_map=len(TIMES),selected_frames=sorted(SELECTED),source_grid='100ms exact5msstates; output326frames/map, sameplannedclock0–32.5.',partial_rule='Ifarmendsbeforecurrentclock,blankitsviewandstateNO RECORDED POSE/end/failure; do notfreezeorinventmotion. Otherarmcontinues. Fixedclock/nooutcomecuts.',camera='Fixedsharedworldup permap; registeredalgorithmcoversplannedandactualxyextents, centerednearpathmidpoint.',terrain='ReadactualrecordedphysicalOBJandverifyagainstvalidatedmesh. AppendeddisplaymeshretainsEVERYphysicaltopvertex/face, onlyaddsbelowgroundclosedskirt/UV; analyticheightfieldhidden. NoMarsreuse.',boundary='RecordedGazeboHarmonic/DARTposesonly; MuJoCodisplay,mj_stepforbidden. Terraintruthonlyevaluation/display. NoTERRAINholes/rocks; robothemispheregapretained.',new_outcome_arrays_opened=False));shutil.copy2(Path(__file__),REG.parent/'render.py')
def closed_mesh(fixture,source,target):
 vertices,faces,_=fixture.read_obj_mesh(source);edges=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]);key=np.sort(edges,axis=1);_,inverse,count=np.unique(key,axis=0,return_inverse=True,return_counts=True);boundary=edges[count[inverse]==1];ids=np.unique(boundary);z=float(vertices[:,2].min()-.08);bottom=np.c_[vertices[ids,:2],np.full(len(ids),z)];mapping={int(i):len(vertices)+j for j,i in enumerate(ids)};center=np.array([[vertices[ids,0].mean(),vertices[ids,1].mean(),z]]);center_id=len(vertices)+len(ids);newfaces=[]
 for i,j in boundary:
  bi,bj=mapping[int(i)],mapping[int(j)];newfaces.extend([[int(i),bi,bj],[int(i),bj,int(j)],[center_id,bj,bi]])
 fullv=np.vstack([vertices,bottom,center]);fullf=np.vstack([faces,np.asarray(newfaces,int)]);lo=vertices[:,:2].min(axis=0);span=np.ptp(vertices[:,:2],axis=0);uv=(fullv[:,:2]-lo)/span
 with target.open('x') as f:
  np.savetxt(f,fullv,fmt='v %.10f %.10f %.10f');np.savetxt(f,uv,fmt='vt %.10f %.10f')
  for row in fullf:f.write('f '+' '.join(f'{int(i)+1}/{int(i)+1}' for i in row)+'\n')
 reread,refaces,_=fixture.read_obj_mesh(target);np.testing.assert_allclose(reread[:len(vertices)],vertices,atol=1e-10,rtol=0);np.testing.assert_array_equal(refaces[:len(faces)],faces)
 return dict(physical_obj=bind(source),physical_top_vertices=len(vertices),physical_top_faces=len(faces),display_vertices=len(fullv),display_faces=len(fullf),top_faces_exact=True,top_vertices_error_bound_m=1e-10,skirt_below_min_height_m=.08)
def replay_plant(config,terrain,physical_mesh,fixture,directory):
 import mujoco
 from spherical_wheel.offroad import TerrainPlant
 directory=directory.resolve();directory.mkdir(parents=True,exist_ok=False);plant=TerrainPlant(config,terrain,directory/'robot',visual_bounds=fixture.PHYSICAL_MESH_BOUNDS);tree=ET.parse(directory/'robot/model_offroad.xml');root=tree.getroot();asset=root.find('asset');world=root.find('worldbody')
 for geom in root.iter('geom'):
  if geom.get('name') in ['terrain_visual','floor']:geom.set('group','4');geom.set('rgba','0 0 0 0')
 display=directory/'closed_display.obj';proof=closed_mesh(fixture,physical_mesh,display);ET.SubElement(asset,'mesh',name='i109_physical_top',file=str(display));body=ET.SubElement(world,'body',name='i109_display_ground');ET.SubElement(body,'geom',name='i109_exact_top_visual',type='mesh',mesh='i109_physical_top',material='terrain_mat',contype='0',conaffinity='0',group='0');path=directory/'robot/replay.xml';ET.indent(tree);tree.write(path,encoding='unicode',xml_declaration=True);model=mujoco.MjModel.from_xml_path(str(path));model.hfield_data[:]=plant.model.hfield_data;assert model.nbody==plant.model.nbody+1;plant.model,plant.data=model,mujoco.MjData(model);plant.reset();return plant,proof

def draw_pose(plant,renderer,log,index,camera,option,viewer):
 import mujoco
 plant.data.qpos[:]=log['qpos'][index];plant.data.qvel[:]=0.;plant._forward();renderer.update_scene(plant.data,camera=camera,scene_option=option);scene=renderer.scene;scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=True
 points=log['planned_xy'];planned=np.array([[x,y,plant.terrain.height(float(x),float(y))+.006] for x,y in points])
 for a,b in zip(planned[:-1],planned[1:]):viewer._line(scene,a,b,np.array([1.,.62,.2,.65]),2.)
 stride=max(1,index//150);trail=np.c_[log['qpos'][:index+1:stride,:2],log['ground_height_m'][:index+1:stride]+.004]
 for a,b in zip(trail[:-1],trail[1:]):viewer._line(scene,a,b,np.array([.1,.85,.95,1.]),3.)
 for x,color in zip([.25,.45,.75,.95],[[.95,.3,.3,.85],[.3,.95,.3,.85],[.3,.5,.95,.85],[.85,.3,.95,.85]]):
  ys=np.linspace(-.2,.2,41);points=np.array([[x,y,plant.terrain.height(x,float(y))+.003] for y in ys])
  for a,b in zip(points[:-1],points[1:]):viewer._line(scene,a,b,np.asarray(color),2.)
 x,y=log['reference_xy'][index];viewer._marker(scene,[x,y,plant.terrain.height(float(x),float(y))+.012],np.array([1.,.62,.2,1.]))
 return renderer.render()

def paths(outer):return dict(precision=outer/'precision.npz',rollout=outer/'rollout.npz',summary=outer/'summary.json',features=outer/'feature_rows.jsonl',outcome=outer/'outcome.json',runtime=outer/'runtime_before_physics.json',ground=outer/'ground_verification_before_episode.json',manifest=outer/'artifact_manifest.json')
def load(ps):
 with np.load(ps['precision'],allow_pickle=False) as z:p={k:z[k].copy() for k in z.files}
 with np.load(ps['rollout'],allow_pickle=False) as z:height=z['ground_height_m'].copy()
 features=[json.loads(x) for x in ps['features'].read_text().splitlines()];assert len(p['time_s'])==len(features)==len(height);log=dict(time_s=p['time_s'],qpos=p['exact_qpos'],qvel=p['exact_qvel'],reference_xy=p['exact_reference_xy'],ground_height_m=height,planned_xy=np.c_[np.linspace(0,1.2,241),np.zeros(241)]);return dict(p=p,log=log,features=features,summary=json.loads(ps['summary'].read_text()))
def textfont(size):
 from PIL import ImageFont
 return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',size)
def composite(clock,runs,plant,renderer,camera,option,viewer,terrain_id,markers,orient):
 from PIL import Image,ImageDraw
 frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame);draw.text((18,12),f'I-109 | {terrain_id} | shaft -1 rad, yaw0/free | shared t={clock:05.2f}s |2x',font=textfont(25),fill='white');draw.text((18,48),'Recorded Gazebo Harmonic/DART | same 1cm physical mesh | native vs S0 (only belt B shaped)',font=textfont(18),fill=(190,205,220));schedule=[]
 for col,(variant,run) in enumerate(runs.items()):
  left=col*PANEL_WIDTH;p=run['p'];log=run['log'];end=float(p['time_s'][-1]);draw.text((left+12,86),'Native N' if variant=='N' else 'S0: matching + continuous B takeover',font=textfont(22),fill='white')
  if clock>end+1e-8:
   draw.rectangle((left,116,left+PANEL_WIDTH-1,616),fill=(28,22,25));draw.text((left+30,300),'NO RECORDED POSE AT THIS TIME',font=textfont(24),fill=(245,177,155));draw.text((left+30,345),f'Recording ended at {end:.3f}s',font=textfont(22),fill='white');draw.text((left+30,390),str(run['summary'].get('failure'))[:65],font=textfont(17),fill=(220,200,190));schedule.append(dict(variant=variant,physical_time_s=clock,source_row=None,recorded_pose_time_s=None,censored=True));continue
  i=int(round(clock/.005));assert i<len(p['time_s']) and abs(p['time_s'][i]-clock)<1e-8;log['qpos']=p['exact_qpos'];frame.paste(Image.fromarray(draw_pose(plant,renderer,log,i,camera,option,viewer)),(left,116));sig=orient(p['exact_qpos'][i:i+1],p['exact_qvel'][i:i+1],p['exact_reference_quat'][i:i+1]);f=run['features'][i]['feature'];native=f.get('native_requested',p['exact_requested'][i]);used=p['exact_applied'][i];actual=p['truth_patch_loads_N'][i];inferred=p['exact_estimated_support_loads_N'][i];actual_label=['shell A/rim','shell B/rim','belt A','belt B'][int(np.argmax(actual))] if sum(actual)>.001 else 'none';inferred_label=['shell A/rim','shell B/rim','belt A','belt B'][int(np.argmax(inferred))] if sum(inferred)>.001 else 'none';alpha=f.get('alpha_after');matching=f.get('matching_B')
  lines=[f'X (m) / cross Y (mm): {p["exact_qpos"][i,0]:+.3f} / {1000*p["exact_qpos"][i,1]:+.1f}',f'Timed error / speed: {1000*np.linalg.norm(p["exact_qpos"][i,:2]-p["exact_reference_xy"][i]):.1f} mm / {1000*np.linalg.norm(p["exact_qvel"][i,:2]):.1f} mm/s',f'Actual support / inferred: {actual_label} / {inferred_label}',f'Actual belt A/B load: {actual[2]:.2f} / {actual[3]:.2f} N',f'Native request B / used B: {native[4]:+.3f} / {used[4]:+.3f} m/s',f'Unmodified belt A used: {used[3]:+.3f} m/s',('B matching / alpha: native' if variant=='N' else f'B matching {"fallback" if matching is None else format(matching,"+.3f")} | alpha {alpha:.3f} | slew {f["slew_limited"]}'),f'Body tilt / native up error: {sig["tilt_deg"][0]:.2f} / {sig["native_up_error_deg"][0]:.2f} deg',f'Full angular speed: {sig["total_angular_deg_s"][0]:.2f} deg/s',f'Shaft: {p["exact_qpos"][i,7]:+.3f}rad | initial:-1rad',f'Profile station a/b/c/d: .25 / .45 / .75 / .95 m']
  for j,line in enumerate(lines):draw.text((left+12,637+j*24),line,font=textfont(17),fill=(230,235,240))
  terminal=i==len(p['time_s'])-1;draw.text((left+12,929),'Terminal new command UNHELD.' if terminal else 'State precedes new command; pressure is last solve only.',font=textfont(17),fill=(224,183,110));schedule.append(dict(variant=variant,physical_time_s=clock,source_row=i,recorded_pose_time_s=float(p['time_s'][i]),censored=False,terminal_new_command_unheld=terminal))
  if col:draw.line((left,83,left,961),fill=(81,94,105),width=2)
 draw.text((18,980),'Orange: planned line/target | Cyan: actual trail | terrain a–d are spatial markers, not measured contact onset',font=textfont(19),fill=(236,190,114));draw.text((18,1017),'No terrain holes/rocks; robot hemisphere seam unchanged. S0 changes only B; A transitions remain native.',font=textfont(18),fill=(186,199,211));draw.text((18,1050),'Bars a:red b:green c:blue d:purple. Physical mesh top shown; analytic mirror differs. Display only; no dynamics.',font=textfont(17),fill=(166,180,193));return np.asarray(frame),schedule

def run(a):
 import imageio.v2 as imageio
 import imageio_ffmpeg
 import mujoco,yaml
 from PIL import Image
 from spherical_wheel import offroad_view as viewer
 assert json.loads(REG.read_text())['sources']==sources();fixture=module(FIXTURE,'i109_display_fixture');terrain=fixture.make_terrain(a.map);ps={v:paths(a.campaign.resolve()/f'{a.map}_{v}') for v in ['N','S0']};stage=a.output.resolve();stage.mkdir(parents=True,exist_ok=False);bindings={};meshes={};models={}
 for variant,files in ps.items():
  for key,p in files.items():assert p.exists(),p;bindings[str(p.relative_to(ROOT))]=bind(p)
  g=json.loads(files['ground'].read_text());mesh=Path(g['world_info']['mesh']);assert bind(mesh)['sha256']==g['actual_mesh_sha256'];meshes[variant]=mesh;bindings[str(mesh.relative_to(ROOT))]=bind(mesh);outer=files['precision'].parent;config=outer/'workspace/gazebo/mirror/model_config.json'
  if not config.exists():
   choices=list((outer/'workspace').rglob('model_config.json'));assert len(choices)==1,choices;config=choices[0]
  models[variant]=dict(config=config,mirror_xml=outer/'workspace/gazebo/mirror/model.xml');bindings[str(config.relative_to(ROOT))]=bind(config);assert models[variant]['mirror_xml'].exists()
 assert bind(meshes['N'])==bind(meshes['S0']);write(stage/'registered_before_arrays.json',dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),registration=bind(REG),sources=sources(),inputs=bindings,map=a.map,physical_window_s=[0,32.5],frames=len(TIMES),partial_rule='Blank unavailable arm; no invented continuation.'))
 runs={variant:load(paths) for variant,paths in ps.items()};allxy=np.vstack([np.array([[0.,0.],[1.2,0.]]),*[r['p']['exact_qpos'][:,:2] for r in runs.values()]]);lo,hi=allxy.min(axis=0),allxy.max(axis=0);lookat=np.r_[.5*(lo+hi),terrain.height(float((lo[0]+hi[0])/2),float((lo[1]+hi[1])/2))];distance=max(2.6,1.8*float(np.max(hi-lo)));camera=viewer._camera(lookat,90.,-28.,distance);config=json.loads(models['N']['config'].read_text());assert bind(models['N']['config'])==bind(models['S0']['config']);orient=module(ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py','i109_display_orientation').orientation
 def forbidden(*args,**kwargs):raise AssertionError('Display attempted dynamics integration')
 with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
  plant,meshproof=replay_plant(config,terrain,meshes['N'],fixture,stage/'scene');geometry=module(ROOT/'results/path_progress_governor_20261128/publication/render.py','i109_robot_display_geometry');robotproof=geometry.robot_geometry_checks({key:dict(value,mirror_xml=str(value['mirror_xml'])) for key,value in models.items()},plant.model,mujoco);option=mujoco.MjvOption();option.geomgroup[3:]=0;schedule=[];video=stage/f'{a.map}_native_vs_S0_full_2x.mp4'
  with mujoco.Renderer(plant.model,height=RENDER_HEIGHT,width=PANEL_WIDTH) as renderer:
   with imageio.get_writer(video,fps=FPS,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
    for i,t in enumerate(TIMES):
     frame,panels=composite(float(t),runs,plant,renderer,camera,option,viewer,a.map,fixture.PROFILE_KNOTS,orient);writer.append_data(frame);schedule.append(dict(frame=i,physical_time_s=float(t),panels=panels))
     if i in SELECTED:imageio.imwrite(stage/f'pose_{t:06.2f}s.jpg',frame,quality=95)
     if i%50==0:print(json.dumps(dict(frame=i,time_s=float(t))),flush=True)
 reader=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(reader);count=0;saved=[]
 for i,data in enumerate(reader):
  count=i+1
  if i in SELECTED:
   name=f'decoded_{i:04d}_{TIMES[i]:06.2f}s.jpg';Image.frombytes('RGB',meta['size'],data).save(stage/name,quality=95);saved.append(name)
 assert count==326 and meta['size']==(WIDTH,HEIGHT) and meta['fps']==FPS;assert all(bind(ROOT/p)==value for p,value in bindings.items());assert json.loads(REG.read_text())['sources']==sources();write(stage/'display_schedule.json',schedule);write(stage/'metadata.json',dict(iteration='I-109',map=a.map,video=dict(**bind(video),frames=count,all_frames_decoded=True,duration_s=meta['duration'],saved_frames=saved),mesh_top_parity=meshproof,robot_geometry=robotproof,camera=dict(lookat=lookat,distance=distance,azimuth=90,elevation=-28),scope='Fixed32.5plannedclock, partialpanelsblanked; recordedposesonly, no dynamics.'))
 write(stage/'artifact_manifest.json',{str(p.relative_to(stage)):bind(p) for p in stage.rglob('*') if p.is_file() and 'scene' not in p.parts});print(json.dumps(dict(output=str(stage),video=bind(video))))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--map',choices=['flat','ramp','bank']);ap.add_argument('--campaign',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
