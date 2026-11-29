"""Compile old I109 models and compare named robot topology, never dynamics/payloads."""
from pathlib import Path
import hashlib,json
import numpy as np
import mujoco
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];out=HERE/'static_model_stage03';out.mkdir(exist_ok=False);base=ROOT/'results/simple_terrain_handoff_20261129/campaign/bank_N/workspace';paths=[base/'mirror/model_offroad.xml',base/'gazebo/mirror/model.xml']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
save(out/'registered_before_static_compile.json',dict(source=bind(Path(__file__)),models={str(p):bind(p) for p in paths},scope='Old XML static named robot comparison; no case arrays and no physics. Numeric IDs are intentionally different.'))
a,b=[mujoco.MjModel.from_xml_path(str(p)) for p in paths];assert a.nq==b.nq==10 and a.nv==b.nv==9;checks={};ids={}
for kind,obj,count,fields in [('body',mujoco.mjtObj.mjOBJ_BODY,a.nbody,['body_mass','body_ipos','body_inertia','body_quat']),('geom',mujoco.mjtObj.mjOBJ_GEOM,a.ngeom,['geom_type','geom_size','geom_pos','geom_quat']),('joint',mujoco.mjtObj.mjOBJ_JOINT,a.njnt,['jnt_type','jnt_axis','jnt_pos'])]:
 for i in range(count):
  name=mujoco.mj_id2name(a,obj,i)
  if not name or name in ['world','terrain_contact','terrain_visual','floor']:continue
  j=mujoco.mj_name2id(b,obj,name);assert j>=0,(kind,name);ids[kind+':'+name]=[i,j]
  for field in fields:
   err=float(np.max(abs(np.asarray(getattr(a,field)[i],float)-np.asarray(getattr(b,field)[j],float))));assert err<1e-12,(name,field,err);checks[name+':'+field]=err
  if kind=='body':assert mujoco.mj_id2name(a,obj,int(a.body_parentid[i]))==mujoco.mj_id2name(b,obj,int(b.body_parentid[j]))
da,db=mujoco.MjData(a),mujoco.MjData(b)
for model,data in [(a,da),(b,db)]:mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
for name in ['fork','carrier','shell_A','shell_B']:
 J=[]
 for model,data in [(a,da),(b,db)]:
  mat=np.zeros((3,model.nv));mujoco.mj_jac(model,data,mat,None,np.array([.02,.03,-.1]),mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name));J.append(mat)
 err=float(np.max(abs(J[0]-J[1])));assert err<1e-12;checks[name+':point_jacobian']=err
save(out/'report.json',dict(passed=True,checks=checks,named_ids=ids,models=[dict(nq=m.nq,nv=m.nv,nbody=m.nbody,ngeom=m.ngeom) for m in [a,b]],qualification='Named robot masses/geometry/axes and static point Jacobians agree; numeric IDs differ because display terrain body is omitted in Gazebo mirror.',physics_steps=0,new_case_arrays_opened=False));print(json.dumps(dict(passed=True,named_robot_checks=len(checks),numeric_ids_intentionally_differ=True)))
