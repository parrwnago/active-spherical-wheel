"""I114 exact native geometry checks for the frozen broad scenic proposal."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'scenic_validation_registered_stage02';OUT=HERE/'scenic_validation_stage02'
PLAN=HERE/'scenic_plan_stage03/spline_candidate_stage01.json'
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def register():
 from spherical_wheel.gazebo.mars import YARD
 sources=[Path(__file__),HERE/'scenic_plan.py',HERE/'scenic_plan_settings.json',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py']
 inputs=[PLAN,HERE/'scenic_plan_stage03/anchors.json',HERE/'scenic_plan_stage03/report.json',HERE/'scenic_plan_registered_stage03/registration.json',HERE/'scenic_plan_registered_stage03/contracts_receipt.json',HERE/'mesh_expectations.json',*sorted(p for p in YARD.rglob('*') if p.is_file())]
 REG.mkdir(exist_ok=False)
 for p in sources:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in sources},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Exactdense nativeplane/triangle checks for frozen offlineA*/Splineproposal BEFORE own geometryreductions; no physics/caseoutcomes. Historical12m route scope-superseded unrun. FDreading limits .0006m/s/.0006m/s² for native40000-point approximate inversearc on~77m curve; actualmaxerrors alwaysreported, not controller/performancegate changes.',fd_limits=dict(velocity_m_s=.0006,acceleration_m_s2=.0006),no_new_controller=True))
def verify():
 r=json.loads((REG/'registration.json').read_text())
 for n,v in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/n)==v,n
 return r
def plane_values(yard,xy):
 x,y=np.asarray(xy).T;col=(x+yard.size/2)/yard.spacing;row=(yard.size/2-y)/yard.spacing;c=np.clip(np.floor(col).astype(int),0,yard.count-2);r=np.clip(np.floor(row).astype(int),0,yard.count-2);u,v=col-c,row-r;h=yard.heights;a,b,d,e=h[r,c],h[r,c+1],h[r+1,c],h[r+1,c+1];upper=u>=v;gx=np.where(upper,b-a,e-d)/yard.spacing;gy=-np.where(upper,e-b,d-a)/yard.spacing;z=np.where(upper,a+u*(b-a)+v*(e-b),a+u*(e-d)+v*(d-a));return np.column_stack([z,gx,gy])
def time_at_distance(path,d):
 d=float(np.clip(d,0,path.length_m));r=path.ramp_s;v=path.speed_m_s
 if d>=v*r/2 and d<=path.length_m-v*r/2:return path.start_s+d/v+r/2
 lo,hi=path.start_s,path.start_s+path.duration_s
 for _ in range(64):
  mid=(lo+hi)/2
  if path._profile(mid)[0]<d:lo=mid
  else:hi=mid
 return (lo+hi)/2
def execute():
 reg=verify();plan=json.loads(PLAN.read_text());s=json.loads((HERE/'scenic_plan_settings.json').read_text());helper=module(HERE/'scenic_plan.py','i114_frozen_scenic_helpers')
 from spherical_wheel.gazebo.mars import MarsYard,SplinePath,feature_triangles
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 OUT.mkdir(exist_ok=False);yard=MarsYard();features=feature_triangles();indexes={n:helper.TriangleIndex(t) for n,t in features.items()};path=SplinePath(plan['waypoints_world_xy_m'],speed_m_s=s['nominal_speed_m_s'],start_s=s['start_s'],ramp_s=s['ramp_s']);assert path.spec()==plan['native_spec']
 distance=np.linspace(0,path.length_m,int(np.ceil(path.length_m/s['route_validation_spacing_m']))+1);sigma=np.interp(distance,path._arc,path._sigma);xy=path.curve(sigma);d1=path.curve(sigma,1);d2=path.curve(sigma,2);norm=np.linalg.norm(d1,axis=1);tan=d1/norm[:,None];curvature=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/norm**3;angle=np.arange(s['corridor_circumference_count'])*2*np.pi/s['corridor_circumference_count'];offset=s['corridor_radius_m']*np.column_stack([np.cos(angle),np.sin(angle)]);corr=np.concatenate([xy[:,None,:],xy[:,None,:]+offset],axis=1).reshape(-1,2);planes=plane_values(yard,corr);routeplanes=plane_values(yard,xy);slopes=np.degrees(np.arctan(np.linalg.norm(planes[:,1:],axis=1)));route_slopes=np.degrees(np.arctan(np.linalg.norm(routeplanes[:,1:],axis=1)));along=np.sum(tan*routeplanes[:,1:],axis=1);cross=np.sum(np.column_stack([-tan[:,1],tan[:,0]])*routeplanes[:,1:],axis=1);feature_report={};feature_top={};route_feature={}
 stride=max(1,int(round(.05/s['route_validation_spacing_m'])));clearance_ids=np.unique(np.r_[np.arange(0,len(xy),stride),len(xy)-1]);clearance_xy=xy[clearance_ids]
 for n,index in indexes.items():
  top=index.top(corr);above=np.where(np.isfinite(top),np.maximum(top-planes[:,0],0.),0.);feature_top[n]=above;center=above.reshape(len(xy),-1)[:,0];route_feature[n]=center;clear=np.array([index.clearance(p,cap=1.) for p in clearance_xy]);bad=np.flatnonzero(above>s['hard_feature_above_dem_m']+1e-12)
  feature_report[n]=dict(corridor_height_above_DEM_max_m=float(above.max()),route_center_height_above_DEM_max_m=float(center.max()),sampled_route_center_length_above_1cm_m=float(np.trapz((center>.01).astype(float),distance)),spawn_XY_clearance_capped_m=index.clearance(xy[0],cap=1.),sampled_route_XY_clearance_min_capped_m=float(clear.min()),clearance_sample_count=len(clear),hard_height_exceedance_sample_count=len(bad),first_hard_exceedance_world_xy_m=corr[bad[0]].tolist() if len(bad) else None,qualification='Exactnative triangle verticalintersection at densecorridor samples; clearance exactat~5cm centers andcapped1m; not continuouscollision/traction certificate.')
 # Independent finite differences expose native inverse-arc lookup approximation.
 probe_distance=np.unique(np.r_[path._arc[::10],distance[np.argmax(curvature)],path.speed_m_s*path.ramp_s/4,path.length_m-path.speed_m_s*path.ramp_s/4]);probe_t=np.array([time_at_distance(path,d) for d in probe_distance]);eps=1e-4;ve=[];ae=[]
 for t in probe_t:
  lo=path(t-eps);mid=path(t);hi=path(t+eps);ve.append(float(np.max(abs((hi[0]-lo[0])/(2*eps)-mid[1]))));ae.append(float(np.max(abs((hi[1]-lo[1])/(2*eps)-mid[2]))))
 anchors=json.loads((HERE/'scenic_plan_stage03/anchors.json').read_text());anchor_dist=[];anchor_indices=[];region_errors=[];previous=0
 for a in anchors:
  k=previous+int(np.argmin(np.linalg.norm(xy[previous:]-np.asarray(a['actual_world_xy_m']),axis=1)));anchor_indices.append(k);anchor_dist.append(float(distance[k]));region_errors.append(float(np.linalg.norm(xy[k]-np.asarray(a['actual_world_xy_m']))));previous=k
 sections=[]
 for k,(a,b) in enumerate(zip(anchor_dist[:-1],anchor_dist[1:])):
  mask=(distance>=a)&(distance<=b);sections.append(dict(index=k,label=anchors[k]['label']+' to '+anchors[k+1]['label'],distance_m=[a,b],time_s=[time_at_distance(path,a),time_at_distance(path,b)],world_xy_endpoints=[xy[anchor_indices[k]].tolist(),xy[anchor_indices[k+1]].tolist()],scenic_anchor_world_xy_m=[anchors[k]['actual_world_xy_m'],anchors[k+1]['actual_world_xy_m']],scenic_region_visit_distances_m=region_errors[k:k+2],DEM_height_range_m=[float(routeplanes[mask,0].min()),float(routeplanes[mask,0].max())],route_facet_slope_max_deg=float(route_slopes[mask].max()),route_grade_along_deg=[float(np.degrees(np.arctan(along[mask])).min()),float(np.degrees(np.arctan(along[mask])).max())],route_grade_cross_deg=[float(np.degrees(np.arctan(cross[mask])).min()),float(np.degrees(np.arctan(cross[mask])).max())],minimum_curve_radius_m=float(1/max(curvature[mask].max(),1e-15)),native_feature_center_height_max_m={n:float(v[mask].max()) for n,v in route_feature.items()}))
 badslope=np.flatnonzero(slopes>s['hard_facet_slope_deg']+1e-12);physicalend=plan['physical_end_s'];checks=dict(corridor_in_DEM_margin=bool(np.all(abs(corr)<=yard.size/2-s['dem_edge_margin_m'])),positive_regular_tangent=bool(norm.min()>1e-6),hard_minimum_curve_radius=bool(1/curvature.max()>=s['hard_minimum_curve_radius_m']),scenic_anchor_regions_visited=bool(max(region_errors)<=s['scenic_anchor_region_radius_m']),spawn_feature_XY_clearance=all(v['spawn_XY_clearance_capped_m']>=s['spawn_any_feature_xy_clearance_m'] for v in feature_report.values()),corridor_facet_slope_bounded=not len(badslope),corridor_native_feature_height_bounded=all(v['hard_height_exceedance_sample_count']==0 for v in feature_report.values()),dense_sample_chord_step_below_1cm=bool(np.linalg.norm(np.diff(xy,axis=0),axis=1).max()<=.01),FD_velocity_approximation=bool(max(ve)<=reg['fd_limits']['velocity_m_s']),FD_acceleration_approximation=bool(max(ae)<=reg['fd_limits']['acceleration_m_s2']))
 report=dict(iteration='I-114',geometry_checks=checks,all_geometry_checks_pass=all(checks.values()),native_route_spec=path.spec(),physical_end_s=physicalend,initial_yaw_deg=path.heading_deg,reference_length_m=path.length_m,world_xy_bounds_minmax_m=[xy.min(axis=0).tolist(),xy.max(axis=0).tolist()],world_xy_span_m=np.ptp(xy,axis=0).tolist(),dense_center_samples=len(xy),dense_corridor_samples=len(corr),maximum_center_sample_chord_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).max()),corridor_facet_slope_deg=dict(max=float(slopes.max()),p95=float(np.percentile(slopes,95)),exceeding25_sample_count=len(badslope),first_exceedance_world_xy_m=corr[badslope[0]].tolist() if len(badslope) else None),corridor_relief_m=float(np.ptp(planes[:,0])),center_DEM_height_range_m=[float(routeplanes[:,0].min()),float(routeplanes[:,0].max())],minimum_curve_radius_m=float(1/curvature.max()),preferred_radius_design_pass=bool(1/curvature.max()>=s['preferred_curve_radius_m']),scenic_region_visit_distances_m=region_errors,maximum_curve_tangent_turnrate_at_cruise_deg_s=float(np.degrees(curvature.max()*path.speed_m_s)),minimum_spline_parameter_speed=float(norm.min()),FD=dict(samples=len(probe_t),epsilon_s=eps,maximum_component_velocity_error_m_s=max(ve),maximum_component_acceleration_error_m_s2=max(ae),limits=reg['fd_limits'],qualification='Existingnative40000-point arc lookup approximate; no exactinverse-arc ornewcontrollerclaim.'),features=feature_report,sections=sections,historical_moderate_screens_descriptive=dict(slope=bool(slopes.max()<=12),relief=bool(np.ptp(planes[:,0])<=.08),feature_clearance=all(v['sampled_route_XY_clearance_min_capped_m']>=1 for v in feature_report.values())),no_physics=True,no_case_outcomes=True,limitation='Denseexactgeometry at sampledXY; not continuouscollision, forcecontact, motorfeasibility or successfultraversal proof.')
 save(OUT/'report.json',report);save(OUT/'sections.json',sections);np.savez_compressed(OUT/'exact_geometry_samples.npz',distance_m=distance,xy_m=xy,tangent=tan,curvature_m_inv=curvature,DEM_height_m=routeplanes[:,0],route_facet_slope_deg=route_slopes,grade_along=along,grade_cross=cross,corridor_xy_m=corr,corridor_facet_slope_deg=slopes,**{n+'_corridor_height_above_DEM_m':v for n,v in feature_top.items()})
 fig,axs=plt.subplots(3,1,figsize=(15,10),sharex=True);axs[0].plot(distance,routeplanes[:,0]);axs[0].set_ylabel('NativeDEMheight(m)');axs[1].plot(distance,np.degrees(np.arctan(along)),label='alonggrade');axs[1].plot(distance,np.degrees(np.arctan(cross)),label='crossgrade');axs[1].legend(loc='upper right');axs[1].set_ylabel('Signedgrade(deg)')
 for n,v in route_feature.items():axs[2].plot(distance,v*1000,label=n)
 axs[2].legend(loc='upper right');axs[2].set(ylabel='FeatureaboveDEM(mm)',xlabel='Plannedarcdistance(m)')
 for ax in axs:
  for d in anchor_dist:ax.axvline(d,c='gray',ls=':',alpha=.5)
  ax.grid(alpha=.2)
 fig.suptitle('I114 broadtour exactsampledgeometry: no physics or traversalsuccessclaim');fig.tight_layout();fig.savefig(OUT/'scenic_exact_terrain_profile.png',dpi=160);plt.close(fig)
 verify();save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(json.dumps({k:v for k,v in report.items() if k not in ['native_route_spec','sections']},indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','run']);a=p.parse_args();register() if a.action=='register' else execute()
