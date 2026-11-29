"""Old I109 initial pose three-panel rendering smoke; no I111 arrays or dynamics."""
from pathlib import Path
import os,importlib.util,json,hashlib,sys
from unittest.mock import patch
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
import mujoco
from PIL import Image
from spherical_wheel import offroad_view as viewer
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];oldcase=ROOT/'results/simple_terrain_handoff_20261129/campaign/bank_N';out=HERE/'static_smoke_stage01';out.mkdir(exist_ok=False)
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
s=importlib.util.spec_from_file_location('i111_static_display',HERE/'render.py');m=importlib.util.module_from_spec(s);sys.modules[s.name]=m;s.loader.exec_module(m);g=json.loads((oldcase/'ground_verification_before_episode.json').read_text());mesh=Path(g['world_info']['mesh']);configpath=oldcase/'workspace/gazebo/mirror/model_config.json';sources=m.sources();save(out/'registered_before_old_pose.json',dict(source=bind(Path(__file__)),inherited_sources=sources,inputs={str(p):bind(p) for p in [oldcase/'precision.npz',oldcase/'feature_rows.jsonl',mesh,configpath]},scope='StaticoldI109initialpose repeated in3panels only; caption/layout/model/physicalmesh setup, notI111candidateoutcomes.'))
with np.load(oldcase/'precision.npz',allow_pickle=False) as z:p={k:z[k][:1].copy() for k in z.files}
row=json.loads((oldcase/'feature_rows.jsonl').open().readline());log=dict(time_s=p['time_s'],qpos=p['exact_qpos'],qvel=p['exact_qvel'],reference_xy=p['exact_reference_xy'],ground_height_m=np.zeros(1),planned_xy=np.c_[np.linspace(0,1.2,241),np.zeros(241)]);runs={arm:dict(p=p,log=log,features=[row],summary={}) for arm in ['N','C','P']};fixture=m.module(m.old.FIXTURE,'i111_static_fixed_fixture');terrain=fixture.make_terrain('bank');config=json.loads(configpath.read_text());orient=m.module(ROOT/'results/baseline_trajectory_suite_20261128/publication/render.py','i111_static_orient').orientation

def forbidden(*args,**kwargs):raise AssertionError('Static display attempted dynamics')
with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
 plant,meshproof=m.old.replay_plant(config,terrain,mesh,fixture,out/'scene');option=mujoco.MjvOption();option.geomgroup[3:]=0;camera=viewer._camera([.6,0,0],90,-28,2.6)
 with mujoco.Renderer(plant.model,height=m.RH,width=m.PW) as renderer:frame,schedule=m.compose(0.,runs,plant,renderer,camera,option,viewer,orient,2.)
 Image.fromarray(frame).save(out/'static_three_panel.png');assert frame.shape==(1080,2160,3)
save(out/'report.json',dict(passed=True,shape=list(frame.shape),mesh_top_parity=meshproof,physics_steps=0,new_case_arrays_opened=False,qualification='AllpanelsuseONEoldI109initialpose; this isnot anI111result. Sourcecolors/captions/units readableaftermanualinspection.'));print(out/'static_three_panel.png')
