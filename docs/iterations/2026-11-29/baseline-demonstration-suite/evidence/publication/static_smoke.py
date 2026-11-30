"""I113 display-model setup using old pose only; not a fresh simulation outcome."""
from pathlib import Path
import importlib.util,hashlib,json,sys,os
from unittest.mock import patch
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
import mujoco
from PIL import Image,ImageDraw
from spherical_wheel import offroad_view as viewer
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;out=HERE/'static_smoke_stage01';out.mkdir(exist_ok=False)
s=importlib.util.spec_from_file_location('i113_static_display',HERE/'render.py');m=importlib.util.module_from_spec(s);sys.modules[s.name]=m;s.loader.exec_module(m);fixture=m.module(BASE/'fixture/terrain_route.py','i113_static_fixture')
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
oldcase=ROOT/'results/simple_terrain_handoff_20261129/campaign/flat_N';oldconfig=oldcase/'workspace/gazebo/mirror/model_config.json';simple=fixture.old.expected_meshes if hasattr(fixture.old,'expected_meshes') else None;worlds=fixture.I109.parent/'validation_stage01/worlds';meshes={terrain:Path(json.loads((worlds/terrain/'world_info.json').read_text())['mesh']) for terrain in ['flat','bank']};meshes['mars']=BASE/'fixture/validation_stage01/marsyard2021_dem.obj'
save(out/'registered_before_static_model.json',dict(source=bind(Path(__file__)),renderer_source=bind(HERE/'render.py'),inputs={str(p.relative_to(ROOT)):bind(p) for p in [oldcase/'precision.npz',oldconfig,*meshes.values()]},scope='Staticdisplaymodelcompile +oldI109initialpose transformedfor viewonly. No newI113casearrays, no dynamics/controller calls.'))
with np.load(oldcase/'precision.npz',allow_pickle=False) as z:q0=z['exact_qpos'][0].copy()
config=json.loads(oldconfig.read_text());frame=Image.new('RGB',(2160,660),(8,17,25));draw=ImageDraw.Draw(frame);draw.text((16,10),'STATIC GEOMETRY SETUP ONLY — old pose transformed for display; not new simulation results',font=m.old.textfont(27),fill='white');proof={};geometry=m.module(ROOT/'results/path_progress_governor_20261128/publication/render.py','i113_static_robot_proof')
def forbidden(*args,**kwargs):raise AssertionError('Static display attempted dynamics')
with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
 for col,terrain in enumerate(m.MAPS):
  site=fixture.site_spec(terrain);R=np.asarray(site['rotation']);origin=np.asarray(site['origin_m']);local=np.array([[x,y] for x in [-.45,1.65] for y in [-.5,.5]]);corners=local@R.T+origin;bounds=(float(corners[:,0].min()),float(corners[:,0].max()),float(corners[:,1].min()),float(corners[:,1].max()));yard=fixture.make_terrain(terrain);plant,proof[terrain]=m.scene(config,terrain,yard,meshes[terrain],bounds,out/('scene_'+terrain),fixture);proof[terrain]['robot']=geometry.robot_geometry_checks({terrain:dict(mirror_xml=str(oldcase/'workspace/gazebo/mirror/model.xml'))},plant.model,mujoco);q=q0.copy();q[:2]=origin+R@q[:2];q[2]+=yard.height(*q[:2]);yaw=np.radians(site['rotation_deg']);quat=np.empty(4);mujoco.mju_mulQuat(quat,[np.cos(yaw/2),0,0,np.sin(yaw/2)],q[3:7]);q[3:7]=quat;path=fixture.make_route('eight',terrain);planned=np.asarray([path(t)[0] for t in np.linspace(1.,129.,401)]);log=dict(qpos=q[None,:],ground_height_m=np.array([yard.height(*q[:2])]),reference_xy=planned[:1],planned_xy=planned);center=origin+R@np.array([.6,0.]);camera=viewer._camera([*center,yard.height(*center)],90+site['rotation_deg'],-28,2.6);option=mujoco.MjvOption();option.geomgroup[3:]=0
  with mujoco.Renderer(plant.model,height=450,width=720) as renderer:pixels=m.draw_pose(plant,renderer,log,0,camera,option,viewer)
  frame.paste(Image.fromarray(pixels),(720*col,90));draw.text((720*col+15,56),terrain.upper()+' | world-up / declared local frame',font=m.old.textfont(22),fill='white');draw.text((720*col+15,555),f'Exact original top triangles: {proof[terrain]["physical_top"]["retained_faces"]}',font=m.old.textfont(19),fill='white');draw.text((720*col+15,586),'No DEM resampling; added skirt is display-only',font=m.old.textfont(18),fill=(190,210,225))
frame.save(out/'three_terrain_static.png');save(out/'report.json',dict(passed=True,proof=proof,physics_steps=0,fresh_case_arrays_opened=False,scope='Allthree displaymodels compiled and rendered fromthe old pose; namedrobotgeometry matches, physicaltopsubset exact. This is setupverification only.'));print(out/'three_terrain_static.png')
