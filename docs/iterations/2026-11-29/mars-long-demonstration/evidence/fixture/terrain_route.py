"""I114 fixed offline-selected nativePolyline reference; unchanged live controller."""
from pathlib import Path
import hashlib,json
import numpy as np
from spherical_wheel.gazebo.mars import PolylinePath,_cruise
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
SETTINGS=json.loads((HERE/'settings.json').read_text());ROUTE_IDS=('long',);TERRAIN_IDS=('mars',)
class LongRoute(PolylinePath):
 kind='i114_native_polyline'
 def __init__(self):
  s=SETTINGS
  super().__init__(s['waypoints_world_xy_m'],speed_m_s=s['nominal_speed_m_s'],start_s=s['start_s'],ramp_s=s['ramp_s'])
  self.goal_hold_s=float(s['goal_hold_s']);self.planned_stop_s=self.start_s+self.duration_s;self.moving_end_s=self.planned_stop_s;self.ideal_goal_end_s=self.planned_stop_s+self.goal_hold_s;self.end_s=float(np.ceil(self.ideal_goal_end_s/s['control_dt_s'])*s['control_dt_s']);self.total_duration_s=self.end_s
  self.prefix_distance_m=np.r_[0.,np.cumsum(self.lengths)];self.section_waypoint_indices=np.asarray(s['section_waypoint_indices'],int);self.section_distance_breakpoints_m=self.prefix_distance_m[self.section_waypoint_indices]
 def leg_state(self,t):
  elapsed=float(np.clip(float(t)-self.start_s,0.,self.duration_s));k=int(np.clip(np.searchsorted(self.leg_starts,elapsed,side='right')-1,0,len(self.lengths)-1));distance,velocity,acceleration=_cruise(elapsed-self.leg_starts[k],self.lengths[k],self.leg_durations[k],self.ramp_s);return k,distance,velocity,acceleration
 def geometric_tangent(self,t):return self.units[self.leg_state(t)[0]].copy()
 def progress(self,t):
  k,d,v,a=self.leg_state(t);return float(np.clip((self.prefix_distance_m[k]+d)/self.length_m,0.,1.)),float(v/self.length_m),float(a/self.length_m)
 def spec(self):
  d=super().spec();d.update(kind=self.kind,route_id='long',terrain_id='mars',moving_end_s=self.planned_stop_s,end_s=self.end_s,planned_stop_s=self.planned_stop_s,total_duration_s=self.total_duration_s,goal_hold_s=self.goal_hold_s,ideal_goal_end_s=self.ideal_goal_end_s,physical_stop_policy='ceil((start+nativePolylineDuration+10)/.005)*.005; less5ms extra goalhold only.',section_labels=SETTINGS['section_labels'],section_waypoint_indices=self.section_waypoint_indices.tolist(),section_distance_breakpoints_m=self.section_distance_breakpoints_m.tolist(),profile='ExistingnativePolyline cruise with1.5s smoothspeed ramps, genuinezero-v/a corners; movinglegs straight. Geometricdirection outgoingatcorner/finalholdlast, no headingtarget.',heading_policy='free; initialyaw followsfirstleg only, no liveheading target',origin_policy='Offlinefixed worldwaypoints, never measured-state reanchor')
  return d
 @classmethod
 def from_spec(cls,spec):
  p=cls()
  if p.spec()!=spec:raise ValueError('Exact fixed I114nativePolyline spec required')
  return p

def make_route(route_id='long',terrain_id='mars'):
 if route_id!='long' or terrain_id!='mars':raise ValueError('Fixed I114long/Mars required')
 return LongRoute()
def route_from_spec(spec,route_id='long',terrain_id='mars'):return LongRoute.from_spec(spec)
def make_terrain(terrain_id='mars'):
 if terrain_id!='mars':raise ValueError('NativeMars required')
 from spherical_wheel.gazebo.mars import MarsYard
 return MarsYard()
def site_spec(terrain_id='mars'):
 p=make_route(terrain_id=terrain_id)
 return dict(terrain_id='mars',origin_m=p.origin.tolist(),rotation_deg=0.,rotation=[[1.,0.],[0.,1.]],initial_yaw_deg=p.heading_deg,shaft_phase_rad=-1.,heading_policy='free; initialyaw followsfirstleg only',route_coordinates='Nativefixed worldXY, no maptransform')
def world_options(terrain_id='mars'):
 p=make_route(terrain_id=terrain_id);lo=p.waypoints.min(axis=0)-1.;hi=p.waypoints.max(axis=0)+1.
 return dict(ground='marsyard2021_dem',heightmap_cell_m=.01,plant_options=dict(visual_bounds=(float(lo[0]),float(hi[0]),float(lo[1]),float(hi[1])),ground_check_points=[p(t)[0].tolist() for t in np.linspace(p.start_s,p.planned_stop_s,9)]))
def phase_tangent(route,time_s):return route.geometric_tangent(time_s)
def reference_phase(route,time_s):return route.progress(time_s)
def section_at(route,time_s):
 d=route.progress(time_s)[0]*route.length_m;i=min(len(SETTINGS['section_labels'])-1,max(0,int(np.searchsorted(route.section_distance_breakpoints_m,d,side='right')-1)));return dict(index=i,label=SETTINGS['section_labels'][i],distance_m=float(d))
def samples(route_id='long',terrain_id='mars',count=None,corridor_radius_m=.15,corridor_count=25):
 route=make_route(route_id,terrain_id);count=int(count or np.ceil(route.length_m/.005)+1);ts=np.linspace(route.start_s,route.planned_stop_s,count);values=[route(t) for t in ts];xy,vel,acc=[np.asarray([v[i] for v in values]) for i in range(3)];angle=np.arange(corridor_count)*2*np.pi/corridor_count;offset=corridor_radius_m*np.column_stack([np.cos(angle),np.sin(angle)]);return dict(time_s=ts,xy_m=xy,velocity_m_s=vel,acceleration_m_s2=acc,tangent=np.array([route.geometric_tangent(t) for t in ts]),corridor_xy_m=np.concatenate([xy[:,None,:],xy[:,None,:]+offset],axis=1).reshape(-1,2),reference_phase=np.array([route.progress(t)[0] for t in ts]))
def verify_generated_world(terrain_id,world_info):
 if terrain_id!='mars':raise ValueError('NativeMars required')
 e=json.loads((HERE/'mesh_expectations.json').read_text())['mars']
 def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
 if digest(world_info['dem_mesh'])!=e['sha256']:raise AssertionError('Nativephysical DEM differs from frozenfixture')
 for n,v in e['source_assets'].items():
  if digest(ROOT/n)!=v['sha256']:raise AssertionError('Native terrain asset differs:'+n)
 if world_info['ground']!='marsyard2021' or world_info['features']!=['lava','rocks_big','rocks_medium'] or abs(world_info['cell_m']-e['cell_m'])>1e-12:raise AssertionError('Native terrain backend differs')
 return dict(passed=True,ground='marsyard2021_dem',dem_mesh_sha256=e['sha256'],source_assets_unchanged=True,native_features=world_info['features'],scope='Setup/evaluation-only mapidentity; no live terraintruth access')
