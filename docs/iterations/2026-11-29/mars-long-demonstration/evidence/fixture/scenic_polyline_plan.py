"""I114 offline longtour route selection with existing nativePolyline cornerstops."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,math,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'scenic_polyline_registered_stage01';OUT=HERE/'scenic_polyline_plan_stage01'
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def register():
 from spherical_wheel.gazebo.mars import YARD
 source=[Path(__file__),HERE/'scenic_polyline_settings.json',HERE/'scenic_plan.py',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py']
 inputs=[*sorted(p for p in YARD.rglob('*') if p.is_file()),ROOT/'generated/model_config.json',HERE/'scenic_plan_stage03/selection_failure.json',HERE/'scenic_plan_registered_stage03/registration.json',HERE/'scenic_validation_stage01/report.json',HERE/'accepted12m_unrun_superseded_by_user_scope/receipt.json']
 REG.mkdir(exist_ok=False)
 for p in source:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in source},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},settings=json.loads((HERE/'scenic_polyline_settings.json').read_text()),scope='Rootapproved existingnativePolyline continuousposition/smoothstop-at-corner route, before own map/A*/RDP reduction. Samecontroller/speed, no physics/outcomes or onlineplanner. Movinglegs straight; directionchanges onlyatgenuinezero-v/a; movingSplinecurvaturecriterion not applicable tostationarycorners. PreserveallrejectedSplinegeometry and unrun12muserscope.'))
def verify():
 r=json.loads((REG/'registration.json').read_text())
 for n,v in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/n)==v,n
 return r
def run():
 verify();s=json.loads((HERE/'scenic_polyline_settings.json').read_text());helper=module(HERE/'scenic_plan.py','i114_frozen_polyline_geometric_helpers')
 from scipy.ndimage import distance_transform_edt,maximum_filter,minimum_filter
 from spherical_wheel.gazebo.mars import MarsYard,feature_triangles,PolylinePath
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 OUT.mkdir(exist_ok=False);yard=MarsYard();features=feature_triangles();indexes={n:helper.TriangleIndex(t) for n,t in features.items()};x0,x1,y0,y1=s['grid_bounds_xy_m'];cell=s['grid_cell_m'];xs=np.arange(x0,x1+cell/2,cell);ys=np.arange(y0,y1+cell/2,cell);xx,yy=np.meshgrid(xs,ys);height=yard.heights_at(xx,yy);slope=helper.facet_field(yard,xx,yy);feature=helper.feature_bound_grid(yard,features,xs,ys);rough=maximum_filter(height,size=3)-minimum_filter(height,size=3);halfdiag=cell/math.sqrt(2);steep=slope>s['hard_facet_slope_deg'];oversize=feature>s['hard_feature_above_dem_m'];blocked=(distance_transform_edt(~steep,sampling=cell)<=s['steep_terrain_inflation_m']+halfdiag)|(distance_transform_edt(~oversize,sampling=cell)<=s['sphere_radius_m']+s['feature_extra_margin_m']+halfdiag)|(abs(xx)>yard.size/2-s['dem_edge_margin_m'])|(abs(yy)>yard.size/2-s['dem_edge_margin_m']);c=s['cost'];cost=c['base']+c['slope_squared_weight']*slope**2+c['above_preferred_slope_squared_weight']*np.maximum(slope-s['preferred_facet_slope_deg'],0)**2+c['feature_height_squared_weight']*(feature/c['feature_height_scale_m'])**2+c['roughness_squared_weight']*(rough/c['roughness_scale_m'])**2
 anchors=[];snap=[]
 for k,p in enumerate(np.asarray(s['anchors_world_xy_m'])):
  candidate=np.column_stack(np.nonzero(~blocked));xy=np.column_stack([xs[candidate[:,1]],ys[candidate[:,0]]]);dist=np.linalg.norm(xy-p,axis=1);eligible=np.flatnonzero(dist<=s['anchor_snap_radius_m']);eligible=eligible[np.argsort(dist[eligible],kind='stable')];selected=None
  for j in eligible:
   q=xy[j]
   if k==0 and min(index.clearance(q,cap=1.) for index in indexes.values())<s['spawn_any_feature_xy_clearance_m']:continue
   selected=candidate[j];break
  if selected is None:raise RuntimeError('No geometricanchor underfrozen criteria:'+str(k))
  anchors.append(selected);q=[float(xs[selected[1]]),float(ys[selected[0]])];snap.append(dict(index=k,label=s['anchor_labels'][k],requested_world_xy_m=p.tolist(),actual_world_xy_m=q,snap_distance_m=float(np.linalg.norm(np.asarray(q)-p))))
 raw_all=[];waypoints=[];leg_reports=[];anchor_waypoint_indices=[0]
 for k,(a,b) in enumerate(zip(anchors[:-1],anchors[1:])):
  raw,info=helper.astar(cost,blocked,a,b,cell);xy=np.column_stack([xs[raw[:,1]],ys[raw[:,0]]]);rdp_settings=dict(s,spline_max_knot_spacing_m=1e9);knots,ids=helper.simplify(xy,blocked,xs,ys,rdp_settings)
  # RDP selects original grid vertices, so minimum nonzero edge>=0.10m;
  # the nativePolyline ramp requirement is>.06*1.5=.09m.
  if np.any(np.linalg.norm(np.diff(knots,axis=0),axis=1)<=s['nominal_speed_m_s']*s['ramp_s']):raise RuntimeError('Corridor-legalRDP produced too short leg; preserve stage')
  raw_all.extend(raw.tolist() if not raw_all else raw[1:].tolist());waypoints.extend(knots.tolist() if not waypoints else knots[1:].tolist());anchor_waypoint_indices.append(len(waypoints)-1);leg_reports.append(dict(index=k,from_label=s['anchor_labels'][k],to_label=s['anchor_labels'][k+1],raw_nodes=len(raw),RDP_waypoints=len(knots),raw_length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),RDP_length_m=float(np.linalg.norm(np.diff(knots,axis=0),axis=1).sum()),**info))
 points=np.asarray(waypoints);path=PolylinePath(points,speed_m_s=s['nominal_speed_m_s'],start_s=s['start_s'],ramp_s=s['ramp_s']);physicalend=float(np.ceil((path.start_s+path.duration_s+s['goal_hold_s'])/s['control_dt_s'])*s['control_dt_s']);raw=np.asarray(raw_all);raw_xy=np.column_stack([xs[raw[:,1]],ys[raw[:,0]]]);corners=[dict(index=i,world_xy_m=points[i].tolist(),nominal_time_s=float(path.start_s+path.leg_starts[i]),reference_velocity_m_s=path(path.start_s+path.leg_starts[i])[1].tolist(),reference_acceleration_m_s2=path(path.start_s+path.leg_starts[i])[2].tolist()) for i in range(1,len(points)-1)];sections=[]
 for k,(a,b) in enumerate(zip(anchor_waypoint_indices[:-1],anchor_waypoint_indices[1:])):
  start=path.start_s+path.leg_starts[a];stop=path.start_s+path.leg_starts[b] if b<len(path.leg_starts) else path.start_s+path.duration_s;sections.append(dict(index=k,label=snap[k]['label']+' to '+snap[k+1]['label'],waypoint_index_range=[a,b],distance_m=[float(path.lengths[:a].sum()),float(path.lengths[:b].sum())],time_s=[float(start),float(stop)],world_xy_endpoints=[points[a].tolist(),points[b].tolist()]))
 report=dict(iteration='I-114',scope='Offlinegeometry-only nativePolyline proposal, exactdensephysicalcorridor validationpending; no physics/caseoutcomes.',native_spec=path.spec(),reference_length_m=path.length_m,nominal_speed_m_s=path.speed_m_s,native_moving_duration_s=path.duration_s,planned_stop_s=path.start_s+path.duration_s,physical_end_s=physicalend,initial_yaw_deg=path.heading_deg,waypoint_count=len(points),moving_leg_count=len(path.lengths),interior_zero_velocity_corner_count=len(points)-2,minimum_leg_length_m=float(path.lengths.min()),world_xy_bounds_minmax_m=[points.min(axis=0).tolist(),points.max(axis=0).tolist()],world_xy_span_m=np.ptp(points,axis=0).tolist(),anchor_waypoint_indices=anchor_waypoint_indices,all_corner_reference_velocity_and_acceleration_zero=all(np.linalg.norm(v['reference_velocity_m_s'])<1e-10 and np.linalg.norm(v['reference_acceleration_m_s2'])<1e-10 for v in corners),anchors=snap,sections=sections,legs=leg_reports,spawn_feature_XY_clearance_m={n:i.clearance(points[0],cap=1.) for n,i in indexes.items()},blocked_fraction=float(blocked.mean()),no_physics=True,no_case_outcomes=True,qualification='Continuousrecording andpositionreference, genuinekinematicstops atcorners. No constantvelocity/allterrainclimbing/trajectorysuccessclaim. Same nativeLQR/observer/FF/caps/freeheading; no onboardmapplanner.')
 save(OUT/'report.json',report);save(OUT/'candidate.json',dict(native_spec=path.spec(),waypoints_world_xy_m=points.tolist(),physical_end_s=physicalend,reference_kind='native_polyline',anchor_waypoint_indices=anchor_waypoint_indices,section_labels=[x['label'] for x in sections]));save(OUT/'sections.json',sections);save(OUT/'corner_stops.json',corners);np.savez_compressed(OUT/'planning_arrays.npz',xs=xs,ys=ys,height_m=height,facet_max_slope_deg=slope,feature_height_bound_m=feature,cost=cost,blocked=blocked,raw_route_xy_m=raw_xy,reference_waypoints_world_xy_m=points)
 fig,axs=plt.subplots(1,2,figsize=(16,9));extent=[-23.5,23.5,-23.5,23.5]
 for ax in axs:
  ax.imshow(yard.heights,extent=extent,origin='upper',cmap='terrain');ax.plot(raw_xy[:,0],raw_xy[:,1],c='cyan',lw=1,label='offlineA*');ax.plot(points[:,0],points[:,1],c='red',lw=1.4,label='nativePolyline stop-at-corner')
  for a in snap:ax.annotate(str(a['index']),a['actual_world_xy_m'],xytext=(5,5),textcoords='offset points',fontsize=9,bbox=dict(facecolor='white',alpha=.8,edgecolor='none'))
  ax.set(aspect='equal',xlabel='NativeworldX(m)',ylabel='NativeworldY(m)');ax.grid(alpha=.2);ax.legend(loc='lower right')
 axs[0].set_title('Fullnative47×47m Marsmap: longposter-sessiontour');axs[1].imshow(np.ma.masked_where(~blocked,blocked),extent=[xs[0]-.05,xs[-1]+.05,ys[0]-.05,ys[-1]+.05],origin='lower',cmap='Greys',alpha=.5,vmin=0,vmax=1);axs[1].set(xlim=(points[:,0].min()-2,points[:,0].max()+2),ylim=(points[:,1].min()-2,points[:,1].max()+2),title='NativePolyline: straightmovinglegs, zero-v/a atallcorners');fig.tight_layout();fig.savefig(OUT/'scenic_polyline_route_map.png',dpi=180);plt.close(fig)
 verify();save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(json.dumps({k:v for k,v in report.items() if k not in ['native_spec','anchors','sections','legs','anchor_waypoint_indices']},indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','run']);a=p.parse_args();register() if a.action=='register' else run()
