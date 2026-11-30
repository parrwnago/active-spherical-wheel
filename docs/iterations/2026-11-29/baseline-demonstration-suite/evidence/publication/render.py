"""I113 exact-physical-mesh recorded-pose demonstrations; never advances dynamics."""
from pathlib import Path
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,os,shutil,sys,xml.etree.ElementTree as ET
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'registered_stage01/registration.json';FIXTURE=BASE/'fixture/terrain_route.py';WIDTH,HEIGHT,PW,RH=2160,1080,720,450;MAPS=['flat','bank','mars'];PRODUCTS=dict(full=dict(speed=2.,step=.1),goal=dict(speed=1.,step=.05))
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);sys.modules[n]=m;s.loader.exec_module(m);return m
old=module(ROOT/'results/simple_terrain_handoff_20261129/publication/render.py','i113_unchanged_mesh_helpers');bind,save=old.bind,old.write

def sources():
 ps=[Path(__file__),HERE/'plan.json',FIXTURE,BASE/'fixture/settings.json',BASE/'fixture/mesh_expectations.json',BASE/'fixture/frozen_stage01/receipt.json',BASE/'evaluation/definitions.json',ROOT/'results/simple_terrain_handoff_20261129/publication/render.py',ROOT/'results/simple_terrain_handoff_20261129/fixture/terrain_route.py',ROOT/'src/spherical_wheel/offroad.py',ROOT/'src/spherical_wheel/offroad_view.py',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'results/path_progress_governor_20261128/publication/render.py',ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py']
 return {str(p.relative_to(ROOT)):bind(p) for p in ps}
def register():
 REG.parent.mkdir(exist_ok=False);save(REG,dict(iteration='I-113',sources=sources(),plan=json.loads((HERE/'plan.json').read_text()),new_case_arrays_opened=False,scope='Exact physicaltopvertices/faces, originalnativeMarsfeaturetriangles; fixedworldup/framealigned camera; recordedposes only. Censoredpanelsblank.'))
 shutil.copy2(Path(__file__),REG.parent/'render.py')
def cropped_original_mesh(source,target,bounds,reader):
 v,f,_=reader(source);tri=v[f];x0,x1,y0,y1=bounds;keep=(tri[:,:,0].max(axis=1)>=x0)&(tri[:,:,0].min(axis=1)<=x1)&(tri[:,:,1].max(axis=1)>=y0)&(tri[:,:,1].min(axis=1)<=y1);faceids=np.flatnonzero(keep);faces=f[keep];ids=np.unique(faces);index=np.full(len(v),-1,int);index[ids]=np.arange(len(ids));vv=v[ids];ff=index[faces];assert len(ff)>0
 with target.open('x') as out:
  np.savetxt(out,vv,fmt='v %.10f %.10f %.10f');np.savetxt(out,ff+1,fmt='f %d %d %d')
 check,checkf,_=reader(target);np.testing.assert_allclose(check,vv,atol=1e-10,rtol=0);np.testing.assert_array_equal(checkf,ff)
 return dict(source=bind(source),source_vertices=len(v),source_faces=len(f),retained_vertices=len(vv),retained_faces=len(ff),source_vertex_ids_sha256=hashlib.sha256(ids.tobytes()).hexdigest(),source_face_ids_sha256=hashlib.sha256(faceids.tobytes()).hexdigest(),top_faces_from_source_exact=True,coordinate_write_error_bound_m=1e-10,resampling=False,bounds=bounds)

def scene(config,terrain_id,terrain,physical_mesh,bounds,directory,fixture):
 import mujoco
 from spherical_wheel.offroad import TerrainPlant
 directory.mkdir(parents=True,exist_ok=False);plant=TerrainPlant(config,terrain,directory/'robot',visual_bounds=bounds);tree=ET.parse(directory/'robot/model_offroad.xml');root=tree.getroot();asset=root.find('asset');world=root.find('worldbody')
 for geom in root.iter('geom'):
  if geom.get('name') in ['terrain_visual','floor']:geom.set('group','4');geom.set('rgba','0 0 0 0')
 proxy=directory/'physical_top_crop.obj';meshproof=cropped_original_mesh(physical_mesh,proxy,bounds,fixture.old.read_obj_mesh);closed=directory/'display_closed_top.obj';closedproof=old.closed_mesh(fixture.old,proxy,closed);ET.SubElement(asset,'mesh',name='i113_physical_top',file=str(closed));body=ET.SubElement(world,'body',name='i113_display_ground');ET.SubElement(body,'geom',name='i113_physical_top_visual',type='mesh',mesh='i113_physical_top',material='terrain_mat',contype='0',conaffinity='0',group='0');features={}
 if terrain_id=='mars':
  from spherical_wheel.gazebo.mars import feature_triangles
  featurebody=ET.SubElement(world,'body',name='i113_original_mars_features');colours={'lava':'0.30 0.25 0.22 1','rocks_big':'0.42 0.33 0.27 1','rocks_medium':'0.48 0.38 0.30 1'}
  for name,tris in feature_triangles().items():
   x0,x1,y0,y1=bounds;keep=(tris[:,:,0].max(axis=1)>=x0)&(tris[:,:,0].min(axis=1)<=x1)&(tris[:,:,1].max(axis=1)>=y0)&(tris[:,:,1].min(axis=1)<=y1);selected=tris[keep];features[name]=dict(source_triangles=len(tris),retained_triangles=len(selected),original_world_pose_preserved=True,resampling=False)
   if not len(selected):continue
   path=directory/(name+'_original_crop.obj')
   with path.open('x') as out:np.savetxt(out,selected.reshape(-1,3),fmt='v %.10f %.10f %.10f');np.savetxt(out,np.arange(1,len(selected)*3+1).reshape(-1,3),fmt='f %d %d %d')
   ET.SubElement(asset,'mesh',name='i113_'+name,file=str(path));ET.SubElement(featurebody,'geom',name='i113_'+name+'_visual',type='mesh',mesh='i113_'+name,contype='0',conaffinity='0',group='0',rgba=colours[name])
  for texture in asset.findall('texture'):
   if texture.get('name')=='terrain_tex':texture.set('rgb1','0.62 0.40 0.27');texture.set('rgb2','0.68 0.45 0.31')
 path=directory/'robot/replay.xml';ET.indent(tree);tree.write(path,encoding='unicode',xml_declaration=True);model=mujoco.MjModel.from_xml_path(str(path));model.hfield_data[:]=plant.model.hfield_data;plant.model,plant.data=model,mujoco.MjData(model);plant.reset();return plant,dict(physical_top=meshproof,closed_display=closedproof,native_features=features,analytic_heightfield_hidden=True,robot_geometry_source='Original generatedmechanicalmodel; additionalgeoms fixeddisplayonly.')

def case_paths(campaign,terrain_id,route_id):
 b=campaign/(terrain_id+'_'+route_id+'_N');return dict(precision=b/'precision.npz',rollout=b/'rollout.npz',summary=b/'summary.json',outcome=b/'outcome.json',ground=b/'ground_verification_before_episode.json',config=b/'workspace/gazebo/mirror/model_config.json',model=b/'workspace/gazebo/mirror/model.xml')
def load_run(ps,key,z):
 with np.load(ps['precision'],allow_pickle=False) as a:p={k:a[k].copy() for k in a.files}
 with np.load(ps['rollout'],allow_pickle=False) as a:height=a['ground_height_m'].copy()
 s={name.split('__',1)[1]:z[name].copy() for name in z.files if name.startswith(key+'__')};step=max(1,int(np.ceil((len(s['path_xy'])-1)/400)));display_path=s['path_xy'][::step]
 if not np.array_equal(display_path[-1],s['path_xy'][-1]):display_path=np.vstack([display_path,s['path_xy'][-1]])
 return dict(p=p,s=s,log=dict(time_s=p['time_s'],qpos=p['exact_qpos'],qvel=p['exact_qvel'],reference_xy=p['exact_reference_xy'],ground_height_m=height,planned_xy=display_path),summary=json.loads(ps['summary'].read_text()))

def draw_pose(plant,renderer,log,index,camera,option,viewer):
 import mujoco
 plant.data.qpos[:]=log['qpos'][index];plant.data.qvel[:]=0.;plant._forward();renderer.update_scene(plant.data,camera=camera,scene_option=option);scene=renderer.scene;scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=True
 path=np.array([[x,y,plant.terrain.height(float(x),float(y))+.006] for x,y in log['planned_xy']])
 for a,b in zip(path[:-1],path[1:]):viewer._line(scene,a,b,np.array([1.,.62,.2,.7]),2.)
 stride=max(1,index//180);trail=np.c_[log['qpos'][:index+1:stride,:2],log['ground_height_m'][:index+1:stride]+.004]
 for a,b in zip(trail[:-1],trail[1:]):viewer._line(scene,a,b,np.array([.1,.85,.95,1.]),3.)
 x,y=log['reference_xy'][index];viewer._marker(scene,[x,y,plant.terrain.height(float(x),float(y))+.012],np.array([1.,.62,.2,1.]))
 return renderer.render()

def compose(clock,runs,plants,renderers,cameras,options,viewer,orient,route_id,speed,verdicts,fixture):
 from PIL import Image,ImageDraw
 frame=Image.new('RGB',(WIDTH,HEIGHT),(8,17,25));draw=ImageDraw.Draw(frame);stop=1.+fixture.SETTINGS['moving_duration_s'][route_id];part='START' if clock<1 else 'MOTION' if clock<stop else 'GOAL HOLD';draw.text((16,10),f'I-113 | unchanged native baseline | {route_id} | shared physical t={clock:06.2f}s | {speed:g}x | {part}',font=old.textfont(26),fill='white');draw.text((16,48),'LQR + momentum observer + inferred-contact feedforward +120ms geometric preparation | no heading helper',font=old.textfont(21),fill=(192,208,223));schedule=[]
 for col,terrain_id in enumerate(MAPS):
  run=runs[terrain_id];p,s=run['p'],run['s'];left=col*PW;end=float(p['time_s'][-1]);title={'flat':'FLAT | yaw0, free heading','bank':'BANK | 6° cross-grade, not global max','mars':'MARS | yaw113°, free heading'}[terrain_id]
  if terrain_id=='mars' and route_id=='eight':title='MARS | ROUGH-STRESS outside moderate screen'
  draw.text((left+12,85),title,font=old.textfont(20),fill='white')
  if clock>end+1e-8:
   draw.rectangle((left,116,left+PW-1,566),fill=(40,21,23));draw.text((left+20,285),'NO RECORDED POSE AT THIS TIME',font=old.textfont(21),fill=(245,175,155));draw.text((left+20,325),f'Recording ended at {end:.3f}s',font=old.textfont(20),fill='white');draw.text((left+20,365),str(run['summary'].get('failure'))[:55],font=old.textfont(18),fill='white');schedule.append(dict(terrain=terrain_id,physical_time_s=clock,censored=True,source_row=None));continue
  i=int(round(clock/.005));assert i<len(p['time_s']) and abs(p['time_s'][i]-clock)<1e-8;pixels=draw_pose(plants[terrain_id],renderers[terrain_id],run['log'],i,cameras[terrain_id],options[terrain_id],viewer);frame.paste(Image.fromarray(pixels),(left,116));o=orient(p['exact_qpos'][i:i+1],p['exact_qvel'][i:i+1],p['exact_reference_quat'][i:i+1]);truth=p['truth_patch_loads_N'][i];est=p['exact_estimated_support_loads_N'][i];family=['shell A/rim','shell B/rim','belt A','belt B'];actual=family[int(np.argmax(truth))] if sum(truth)>.001 else 'none';inferred=family[int(np.argmax(est))] if sum(est)>.001 else 'none';u,r=p['exact_applied'][i],p['exact_requested'][i]
  lines=[f'Timed / nearest distance: {s["timed_error_m"][i]*1000:.1f} / {s["geometric_error_m"][i]*1000:.1f}mm',f'Phase-local cross / along: {s["signed_cross_m"][i]*1000:+.1f} / {s["signed_along_clock_m"][i]*1000:+.1f}mm',f'Known phase u / XY speed: {s["reference_phase_u"][i]:.3f} / {s["xy_speed_m_s"][i]*1000:.1f}mm/s',f'Actual support / inferred: {actual} / {inferred}',f'Belt A request / applied: {r[3]:+.3f} / {u[3]:+.3f}m/s',f'Belt B request / applied: {r[4]:+.3f} / {u[4]:+.3f}m/s',f'Body tilt / target error: {o["tilt_deg"][0]:.2f} / {o["native_up_error_deg"][0]:.2f}deg',f'Full angular speed: {o["total_angular_deg_s"][0]:.2f}deg/s',f'Goal distance: {s["goal_distance_m"][i]*1000:.1f}mm',f'Fixed application screen: {verdicts[terrain_id]}',f'Shaft start: −1rad | belt operating cap: .60m/s']
  for j,line in enumerate(lines):draw.text((left+12,585+j*27),line,font=old.textfont(18),fill=(232,238,242))
  terminal=i==len(p['time_s'])-1;draw.text((left+12,905),'Terminal new command UNHELD' if terminal else 'State precedes new command; truth load is last solve',font=old.textfont(16),fill=(229,188,115));schedule.append(dict(terrain=terrain_id,physical_time_s=clock,censored=False,source_row=i,recorded_pose_time_s=float(p['time_s'][i]),terminal_new_command_unheld=terminal))
  if col:draw.line((left,83,left,952),fill=(82,98,108),width=2)
 draw.text((16,970),'Orange: nominal path/target | cyan: actual trail | same LOCAL shapes/clock; Mars uses a different declared world site/yaw',font=old.textfont(19),fill=(235,192,115));draw.text((16,1007),'Final2s: goal≤20mm, XY speed≤.02m/s, target error≤2°, tilt≤15°, FULL angular speed≤2.865°/s. Completion is separate.',font=old.textfont(18),fill=(190,207,222));draw.text((16,1044),'Recorded Gazebo/DART poses only; exact physical DEM/mesh tops + original Mars rocks. No resampling or dynamics replay.',font=old.textfont(17),fill=(171,190,205));return np.asarray(frame),schedule

def run(a):
 import mujoco,imageio.v2 as imageio,imageio_ffmpeg
 from PIL import Image
 from spherical_wheel import offroad_view as viewer
 reg=json.loads(REG.read_text());assert reg['sources']==sources();fixture=module(FIXTURE,'i113_frozen_display_fixture');end=float(fixture.SETTINGS['total_duration_s'][a.route]);start=0. if a.product=='full' else end-10.;spec=PRODUCTS[a.product];times=start+np.arange(round((end-start)/spec['step'])+1)*spec['step'];stop=1.+fixture.SETTINGS['moving_duration_s'][a.route];selected_clocks=[0.,1.,1.+.25*(stop-1),1.+.5*(stop-1),1.+.75*(stop-1),stop,end-8,end-5,end-2,end];selected={int(round((t-start)/spec['step'])) for t in selected_clocks if start<=t<=end};out=a.output.resolve();out.mkdir(exist_ok=False);paths={terrain:case_paths(a.campaign.resolve(),terrain,a.route) for terrain in MAPS};inputs=[a.evaluation.resolve(),a.evaluation.resolve().with_name('signals.npz')];meshes={};models={}
 for terrain,ps in paths.items():
  inputs+=list(ps.values());g=json.loads(ps['ground'].read_text());info=g['world_info'];fixture.verify_generated_world(terrain,info);mesh=Path(info['dem_mesh'] if terrain=='mars' else info['mesh']);meshes[terrain]=mesh;inputs.append(mesh);models[terrain]=dict(mirror_xml=str(ps['model']))
 save(out/'registered_before_arrays.json',dict(registration=bind(REG),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},route=a.route,product=a.product,physical_window_s=[start,end],frames=len(times),scope=reg['scope']));r=json.loads(a.evaluation.read_text());verdicts={terrain:r['cases'][terrain+'_'+a.route+'_N']['decision'].replace('PASS_DECLARED_DEMO_CASE','PASS').replace('LIMITATIONS_REMAIN','LIMITATIONS') for terrain in MAPS}
 with np.load(a.evaluation.with_name('signals.npz'),allow_pickle=False) as z:runs={terrain:load_run(ps,terrain+'_'+a.route+'_N',z) for terrain,ps in paths.items()}
 all_local=np.vstack([*[x['s']['local_xy'] for x in runs.values()],runs['flat']['s']['path_local_xy']]);lo,hi=all_local.min(axis=0),all_local.max(axis=0);local_center=(lo+hi)/2;local_span=float(max(np.max(hi-lo),.8));distance=max(2.6,1.8*local_span);local_pad=.45;localcorners=np.array([[x,y] for x in [lo[0]-local_pad,hi[0]+local_pad] for y in [lo[1]-local_pad,hi[1]+local_pad]]);plants={};proof={};cameras={};options={};renderers={};geometry=module(ROOT/'results/path_progress_governor_20261128/publication/render.py','i113_display_robot_checks');orient=module(ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py','i113_orientation').orientation
 def forbidden(*args,**kwargs):raise AssertionError('Display attempted dynamics integration')
 with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
  for terrain in MAPS:
   frame=fixture.site_spec(terrain);R=np.asarray(frame['rotation']);origin=np.asarray(frame['origin_m']);corners=localcorners@R.T+origin;bounds=(float(corners[:,0].min()),float(corners[:,0].max()),float(corners[:,1].min()),float(corners[:,1].max()));yard=fixture.make_terrain(terrain);center=origin+R@local_center;config=json.loads(paths[terrain]['config'].read_text());plants[terrain],proof[terrain]=scene(config,terrain,yard,meshes[terrain],bounds,out/('scene_'+terrain),fixture);proof[terrain]['robot_geometry']=geometry.robot_geometry_checks({terrain:models[terrain]},plants[terrain].model,mujoco);lookat=[*center,float(yard.height(*center))];cameras[terrain]=viewer._camera(lookat,90.+frame['rotation_deg'],-28.,distance);options[terrain]=mujoco.MjvOption();options[terrain].geomgroup[3:]=0;renderers[terrain]=mujoco.Renderer(plants[terrain].model,height=RH,width=PW)
  video=out/f'{a.route}_three_terrains_{a.product}_{spec["speed"]:g}x.mp4';schedule=[]
  try:
   with imageio.get_writer(video,fps=20,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
    for i,t in enumerate(times):
     pixels,panels=compose(float(t),runs,plants,renderers,cameras,options,viewer,orient,a.route,spec['speed'],verdicts,fixture);writer.append_data(pixels);schedule.append(dict(frame=i,physical_time_s=float(t),panels=panels))
     if i in selected:imageio.imwrite(out/f'pose_{t:07.2f}s.jpg',pixels,quality=95)
     if i%100==0:print(json.dumps(dict(frame=i,time_s=float(t))),flush=True)
  finally:
   for renderer in renderers.values():renderer.close()
 stream=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(stream);count=0
 for i,pixels in enumerate(stream):
  count=i+1
  if i in selected:Image.frombytes('RGB',meta['size'],pixels).save(out/f'decoded_{i:04d}_{times[i]:07.2f}s.jpg',quality=95)
 assert count==len(times) and meta['size']==(WIDTH,HEIGHT) and meta['fps']==20;assert reg['sources']==sources()
 for path in inputs:assert bind(path)==json.loads((out/'registered_before_arrays.json').read_text())['inputs'][str(path.relative_to(ROOT))]
 save(out/'display_schedule.json',schedule);save(out/'metadata.json',dict(route=a.route,product=a.product,video=dict(**bind(video),frames=count,all_frames_decoded=True,fps=20,dimensions=meta['size'],duration_s=meta['duration']),physical_window_s=[start,end],geometry=proof,camera=dict(local_center=local_center,local_extent=[lo,hi],distance=distance,elevation_deg=-28,azimuth='90deg+knownmapframe',worldup=True),scope=reg['scope']));save(out/'artifact_manifest.json',{str(p.relative_to(out)):bind(p) for p in out.rglob('*') if p.is_file() and not any(x.startswith('scene_') for x in p.parts)});print(video)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--evaluation',type=Path);p.add_argument('--route',choices=['straight','s','eight']);p.add_argument('--product',choices=PRODUCTS);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
