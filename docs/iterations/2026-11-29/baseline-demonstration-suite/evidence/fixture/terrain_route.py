"""I113 result-owned routes and native terrain adapters; no controller changes."""
from pathlib import Path
import copy,importlib.util,json
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
SETTINGS=json.loads((HERE/'settings.json').read_text());TERRAIN_IDS=tuple(SETTINGS['terrain_ids']);ROUTE_IDS=tuple(SETTINGS['route_ids'])
I109=ROOT/'results/simple_terrain_handoff_20261129/fixture/terrain_route.py'
s=importlib.util.spec_from_file_location('_i113_immutable_i109_fixture',I109);old=importlib.util.module_from_spec(s);s.loader.exec_module(old)

def site_spec(terrain_id):
 if terrain_id not in TERRAIN_IDS:raise ValueError('Fixed I113 terrain required')
 mars=terrain_id=='mars';angle=float(SETTINGS['mars_rotation_deg'] if mars else 0.);r=np.radians(angle);c,t=np.cos(r),np.sin(r)
 return dict(terrain_id=terrain_id,origin_m=SETTINGS['mars_anchor_m'].copy() if mars else [0.,0.],rotation_deg=angle,rotation=[[float(c),float(-t)],[float(t),float(c)]],initial_yaw_deg=angle,shaft_phase_rad=-1.,heading_policy='free; geometric frame is not a live heading target')

def make_terrain(terrain_id):
 if terrain_id in ('flat','bank'):return old.make_terrain(terrain_id)
 if terrain_id=='mars':
  from spherical_wheel.gazebo.mars import MarsYard
  return MarsYard()
 raise ValueError('Fixed I113 terrain required')

def world_options(terrain_id):
 if terrain_id in ('flat','bank'):return old.world_options()
 frame=site_spec(terrain_id);origin=np.asarray(frame['origin_m']);R=np.asarray(frame['rotation']);x0,x1,y0,y1=SETTINGS['local_visual_bounds_m'];corners=np.array([[x,y] for x in [x0,x1] for y in [y0,y1]])@R.T+origin
 points=np.asarray(old.SETTINGS['ground_check_points_m'])@R.T+origin
 return dict(ground='marsyard2021_dem',heightmap_cell_m=.01,plant_options=dict(visual_bounds=(float(corners[:,0].min()),float(corners[:,0].max()),float(corners[:,1].min()),float(corners[:,1].max())),ground_check_points=points.tolist()))

class AnalyticRoute:
 def __init__(self,route_id,terrain_id):
  if route_id not in ('s','eight'):raise ValueError('Analytic S/eight required')
  self.route_id=route_id;self.terrain_id=terrain_id;self.kind='i113_'+route_id;self.frame=site_spec(terrain_id)
  self.origin=np.asarray(self.frame['origin_m'],float);self.rotation=np.asarray(self.frame['rotation'],float);self.start_s=1.;self.duration_s=float(SETTINGS['moving_duration_s'][route_id]);self.goal_hold_s=10.;self.planned_stop_s=self.start_s+self.duration_s;self.total_duration_s=self.planned_stop_s+self.goal_hold_s
  first=self.rotation@self.shape_derivatives(0.)[1];self.direction=first/np.linalg.norm(first);self.heading_deg=float(np.degrees(np.arctan2(first[1],first[0])))
 def progress(self,time_s):
  t=float(time_s)
  if not np.isfinite(t):raise ValueError('Finite reference clock required')
  if t<=self.start_s:return 0.,0.,0.
  if t>=self.planned_stop_s:return 1.,0.,0.
  r=(t-self.start_s)/self.duration_s
  return float(np.clip(r**3*(10.+r*(-15.+6.*r)),0.,1.)),30.*r*r*(1.-r)**2/self.duration_s,60.*r*(1.-r)*(1.-2.*r)/self.duration_s**2
 def shape_derivatives(self,u):
  u=float(u)
  if not np.isfinite(u) or not 0.<=u<=1.:raise ValueError('Finite unit geometric phase required')
  k=2*np.pi
  if self.route_id=='s':
   pos=np.array([1.2*u,.12*np.sin(k*u)]);first=np.array([1.2,.12*k*np.cos(k*u)]);second=np.array([0.,-.12*k*k*np.sin(k*u)])
  else:
   pos=np.array([.6*(1.-np.cos(k*u)),.12*np.sin(2*k*u)]);first=np.array([.6*k*np.sin(k*u),.24*k*np.cos(2*k*u)]);second=np.array([.6*k*k*np.cos(k*u),-.48*k*k*np.sin(2*k*u)])
  if u in (0.,1.):pos=np.array([1.2*u if self.route_id=='s' else 0.,0.])
  return pos,first,second
 def __call__(self,t):
  u,du,ddu=self.progress(t);q,dq,ddq=self.shape_derivatives(u)
  return self.origin+self.rotation@q,self.rotation@dq*du,self.rotation@(ddq*du*du+dq*ddu)
 def geometric_tangent(self,t):
  first=self.rotation@self.shape_derivatives(self.progress(t)[0])[1];return first/np.linalg.norm(first)
 def derivative_certificate(self):
  k=2*np.pi
  maximum_first=np.sqrt(1.2**2+(.12*k)**2) if self.route_id=='s' else np.sqrt((.6*k)**2+(.24*k)**2)
  minimum_first=1.2 if self.route_id=='s' else .24*k
  maximum_second=.12*k*k if self.route_id=='s' else np.sqrt((.6*k*k)**2+(.48*k*k)**2)
  return dict(minimum_tangent_norm=float(minimum_first),maximum_tangent_norm=float(maximum_first),maximum_second_norm=float(maximum_second),global_speed_bound_m_s=float(maximum_first*1.875/self.duration_s),global_acceleration_bound_m_s2=float((maximum_second*1.875**2+maximum_first*(10/np.sqrt(3)))/self.duration_s**2),proof='Analytic component norm bounds and quintic max du=1.875/T, max absddu=10/sqrt(3)/T². Eight tangent norm minimum follows increasing quadratic in sin²(2piu).')
 def spec(self):
  return dict(kind=self.kind,route_id=self.route_id,terrain_id=self.terrain_id,origin=self.origin.tolist(),rotation=self.rotation.tolist(),frame=copy.deepcopy(self.frame),start_s=self.start_s,duration_s=self.duration_s,planned_stop_s=self.planned_stop_s,goal_hold_s=self.goal_hold_s,total_duration_s=self.total_duration_s,geometry='[1.2u,.12sin(2piu)]' if self.route_id=='s' else '[.6(1-cos(2piu)),.12sin(4piu)]',progress='u=10r^3-15r^4+6r^5, r=(t-1)/T; exact endpoint holds',origin_policy='Declared fixture frame only; never measured-state reanchor',heading_policy='free; route tangent is evaluation geometry only')
 @classmethod
 def from_spec(cls,spec):
  result=cls(spec['route_id'],spec['terrain_id'])
  if result.spec()!=spec:raise ValueError('Exact fixed I113 route spec required')
  return result

def make_route(route_id,terrain_id):
 if route_id not in ROUTE_IDS or terrain_id not in TERRAIN_IDS:raise ValueError('Fixed I113 route/map required')
 if route_id!='straight':return AnalyticRoute(route_id,terrain_id)
 if terrain_id in ('flat','bank'):return old.make_route()  # Deliberately no identity transform or arithmetic.
 from spherical_wheel.offroad_experiments import ReferencePath
 frame=site_spec(terrain_id);route=ReferencePath(**{**old.SETTINGS['route'],'heading_deg':frame['rotation_deg'],'origin':frame['origin_m']})
 route.goal_hold_s=10.;route.total_duration_s=32.5;route.planned_stop_s=22.5;route.kind='i109_straight_cruise';route.route_id='straight'
 return route

def route_from_spec(spec,route_id,terrain_id):
 result=make_route(route_id,terrain_id)
 if result.spec()!=spec:raise ValueError('Exact fixed I113 route/map spec required')
 return result

def phase_tangent(route,time_s):
 if hasattr(route,'geometric_tangent'):return route.geometric_tangent(time_s)
 return route.direction.copy()

def reference_phase(route,time_s):
 """Known geometric phase/rate/acceleration; never nearest-path branch."""
 value=route.progress(time_s)
 return value if isinstance(route,AnalyticRoute) else tuple(float(x)/route.distance_m for x in value)

def samples(route_id,terrain_id,count=1601,corridor_radius_m=.15,corridor_count=25):
 path=make_route(route_id,terrain_id);times=np.linspace(path.start_s,path.start_s+path.duration_s,int(count));values=[path(t) for t in times];xy,velocity,acceleration=[np.asarray([v[i] for v in values]) for i in range(3)]
 angles=np.arange(int(corridor_count))*2*np.pi/int(corridor_count);offset=corridor_radius_m*np.column_stack([np.cos(angles),np.sin(angles)])
 return dict(time_s=times,xy_m=xy,velocity_m_s=velocity,acceleration_m_s2=acceleration,tangent=np.asarray([phase_tangent(path,t) for t in times]),corridor_xy_m=np.concatenate([xy[:,None,:],xy[:,None,:]+offset],axis=1).reshape(-1,2))

def expected_simple_meshes():
 values=json.loads((I109.parent/'mesh_expectations.json').read_text());return {name:copy.deepcopy(values[name]) for name in ('flat','bank')}

def verify_generated_world(terrain_id,world_info):
 """Setup-only physical source/mesh identity; never part of live control."""
 import hashlib
 def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
 if terrain_id in ('flat','bank'):
  spec=importlib.util.spec_from_file_location('_i113_original_mesh_contract',I109.parent/'mesh_contract.py');contract=importlib.util.module_from_spec(spec);spec.loader.exec_module(contract)
  return contract.verify_generated_mesh(terrain_id,world_info)
 if terrain_id!='mars':raise ValueError('Fixed I113 terrain required')
 expected=json.loads((HERE/'mesh_expectations.json').read_text())['mars'];mesh=Path(world_info['dem_mesh'])
 if digest(mesh)!=expected['sha256']:raise AssertionError('Native Mars DEM mesh differs from registered static mesh')
 for name,b in expected['source_assets'].items():
  if digest(ROOT/name)!=b['sha256']:raise AssertionError('Native Mars source asset changed: '+name)
 if world_info['ground']!='marsyard2021' or world_info['features']!=['lava','rocks_big','rocks_medium'] or abs(world_info['cell_m']-expected['cell_m'])>1e-12:raise AssertionError('Native Mars backend/feature identity differs')
 return dict(passed=True,ground='marsyard2021_dem',dem_mesh_sha256=expected['sha256'],native_source_assets_unchanged=True,features=world_info['features'],scope='Exact static native DEM triangles and original feature assets, setup only; no old trajectory parity claim.')
