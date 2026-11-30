"""I114 final source-bound nativePolyline contracts and exact sampled corridor."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,subprocess,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'polyline_validation_registered_stage01';OUT=HERE/'polyline_validation_stage01'
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def register():
 from spherical_wheel.gazebo.mars import YARD
 source=[Path(__file__),HERE/'terrain_route.py',HERE/'settings.json',HERE/'test_contracts.py',HERE/'scenic_polyline_plan.py',HERE/'scenic_polyline_settings.json',HERE/'scenic_plan.py',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py']
 inputs=[HERE/'scenic_polyline_plan_stage01/candidate.json',HERE/'scenic_polyline_plan_stage01/report.json',HERE/'scenic_polyline_plan_stage01/sections.json',HERE/'scenic_polyline_registered_stage01/registration.json',HERE/'mesh_expectations.json',*sorted(p for p in YARD.rglob('*') if p.is_file())]
 REG.mkdir(exist_ok=False)
 for p in source:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in source},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='FinalnativePolyline source/candidate/criteria bound BEFORE own referencecontracts and exactnativecorridor reduction. Samecontroller, no physics/caseoutcomes. Allmovinglegs straight; genuinezero-v/a cornerstops replace rejectednonzero-speedSplinecurvature. R.25/.5design checks applyto movingSpline candidates only, notstationaryPolylinecorners.'))
def verify():
 r=json.loads((REG/'registration.json').read_text())
 for n,v in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/n)==v,n
 return r
def contracts():
 verify();r=subprocess.run([sys.executable,str(HERE/'test_contracts.py')],cwd=ROOT,capture_output=True,text=True);save(REG/'contracts_receipt.json',dict(exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr,scope='Six finalnativePolyline referencecontracts, includes unchangednativebyteparity andallcornerstops. No physics/fullrepositorysuite.'));print(r.stdout+r.stderr);raise SystemExit(r.returncode)
def plane_values(yard,xy):
 x,y=np.asarray(xy).T;col=(x+yard.size/2)/yard.spacing;row=(yard.size/2-y)/yard.spacing;c=np.clip(np.floor(col).astype(int),0,yard.count-2);r=np.clip(np.floor(row).astype(int),0,yard.count-2);u,v=col-c,row-r;h=yard.heights;a,b,d,e=h[r,c],h[r,c+1],h[r+1,c],h[r+1,c+1];upper=u>=v;gx=np.where(upper,b-a,e-d)/yard.spacing;gy=-np.where(upper,e-b,d-a)/yard.spacing;z=np.where(upper,a+u*(b-a)+v*(e-b),a+u*(e-d)+v*(d-a));return np.column_stack([z,gx,gy])
def execute():
 verify();assert json.loads((REG/'contracts_receipt.json').read_text())['exit_code']==0;f=module(HERE/'terrain_route.py','i114_exact_native_polyline');helper=module(HERE/'scenic_plan.py','i114_bound_trianglehelpers');s=json.loads((HERE/'scenic_polyline_settings.json').read_text());plan=json.loads((HERE/'scenic_polyline_plan_stage01/report.json').read_text());path=f.make_route()
 from spherical_wheel.gazebo.mars import MarsYard,feature_triangles
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 OUT.mkdir(exist_ok=False);yard=MarsYard();features=feature_triangles();indexes={n:helper.TriangleIndex(t) for n,t in features.items()};parts=[];distances=[]
 for k,(p,length,u) in enumerate(zip(path.waypoints[:-1],path.lengths,path.units)):
  d=np.linspace(0.,length,int(np.ceil(length/s['route_validation_spacing_m']))+1)
  if k:d=d[1:]
  parts.append(p+d[:,None]*u);distances.append(path.prefix_distance_m[k]+d)
 xy=np.concatenate(parts);distance=np.concatenate(distances);leg_index=np.clip(np.searchsorted(path.prefix_distance_m,distance,side='right')-1,0,len(path.lengths)-1);tan=path.units[leg_index];angle=np.arange(s['corridor_circumference_count'])*2*np.pi/s['corridor_circumference_count'];offset=s['corridor_radius_m']*np.column_stack([np.cos(angle),np.sin(angle)]);corr=np.concatenate([xy[:,None,:],xy[:,None,:]+offset],axis=1).reshape(-1,2);planes=plane_values(yard,corr);routeplanes=plane_values(yard,xy);slopes=np.degrees(np.arctan(np.linalg.norm(planes[:,1:],axis=1)));route_slopes=np.degrees(np.arctan(np.linalg.norm(routeplanes[:,1:],axis=1)));along=np.sum(tan*routeplanes[:,1:],axis=1);cross=np.sum(np.column_stack([-tan[:,1],tan[:,0]])*routeplanes[:,1:],axis=1);feature_report={};feature_top={};route_feature={};clearance_xy=xy[np.unique(np.r_[np.arange(0,len(xy),10),len(xy)-1])]
 for n,index in indexes.items():
  top=index.top(corr);above=np.where(np.isfinite(top),np.maximum(top-planes[:,0],0.),0.);feature_top[n]=above;center=above.reshape(len(xy),-1)[:,0];route_feature[n]=center;clear=np.array([index.clearance(p,cap=1.) for p in clearance_xy]);bad=np.flatnonzero(above>s['hard_feature_above_dem_m']+1e-12);feature_report[n]=dict(corridor_height_above_DEM_max_m=float(above.max()),route_center_height_above_DEM_max_m=float(center.max()),sampled_route_center_length_above_1cm_m=float(np.trapz((center>.01).astype(float),distance)),spawn_XY_clearance_capped_m=index.clearance(xy[0],cap=1.),sampled_route_XY_clearance_min_capped_m=float(clear.min()),clearance_sample_count=len(clear),hard_height_exceedance_sample_count=len(bad),first_hard_exceedance_world_xy_m=corr[bad[0]].tolist() if len(bad) else None)
 sections=[]
 for v in plan['sections']:
  a,b=v['distance_m'];mask=(distance>=a-1e-10)&(distance<=b+1e-10);sections.append(dict(v,DEM_height_range_m=[float(routeplanes[mask,0].min()),float(routeplanes[mask,0].max())],route_facet_slope_max_deg=float(route_slopes[mask].max()),route_grade_along_deg=[float(np.degrees(np.arctan(along[mask])).min()),float(np.degrees(np.arctan(along[mask])).max())],route_grade_cross_deg=[float(np.degrees(np.arctan(cross[mask])).min()),float(np.degrees(np.arctan(cross[mask])).max())],native_feature_center_height_max_m={n:float(vv[mask].max()) for n,vv in route_feature.items()}))
 badslope=np.flatnonzero(slopes>s['hard_facet_slope_deg']+1e-12);corners=json.loads((HERE/'scenic_polyline_plan_stage01/corner_stops.json').read_text());cornerstop=all(np.linalg.norm(v['reference_velocity_m_s'])<1e-10 and np.linalg.norm(v['reference_acceleration_m_s2'])<1e-10 for v in corners);checks=dict(corridor_in_DEM_margin=bool(np.all(abs(corr)<=yard.size/2-s['dem_edge_margin_m'])),spawn_feature_XY_clearance=all(v['spawn_XY_clearance_capped_m']>=s['spawn_any_feature_xy_clearance_m'] for v in feature_report.values()),corridor_facet_slope_bounded=not len(badslope),corridor_native_feature_height_bounded=all(v['hard_height_exceedance_sample_count']==0 for v in feature_report.values()),dense_sample_chord_step_below_1cm=bool(np.linalg.norm(np.diff(xy,axis=0),axis=1).max()<=.01),all_corners_genuine_zero_velocity_acceleration=cornerstop,nativePolyline_minimum_leg_length=bool(path.lengths.min()>.09),fixed_spec_roundtrip=f.route_from_spec(path.spec()).spec()==path.spec(),native_physical_clock_matches_proposal=path.end_s==plan['physical_end_s'])
 report=dict(iteration='I-114',geometry_checks=checks,all_geometry_checks_pass=all(checks.values()),route=path.spec(),native_route_spec=plan['native_spec'],site=f.site_spec(),world_options=f.world_options(),physical_end_s=path.end_s,planned_stop_s=path.planned_stop_s,initial_yaw_deg=path.heading_deg,reference_length_m=path.length_m,waypoint_count=len(path.waypoints),moving_leg_count=len(path.lengths),interior_zero_velocity_corner_count=len(corners),minimum_leg_length_m=float(path.lengths.min()),world_xy_bounds_minmax_m=[xy.min(axis=0).tolist(),xy.max(axis=0).tolist()],world_xy_span_m=np.ptp(xy,axis=0).tolist(),dense_center_samples=len(xy),dense_corridor_samples=len(corr),maximum_center_sample_chord_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).max()),corridor_facet_slope_deg=dict(max=float(slopes.max()),p95=float(np.percentile(slopes,95)),exceeding25_sample_count=len(badslope),first_exceedance_world_xy_m=corr[badslope[0]].tolist() if len(badslope) else None),corridor_relief_m=float(np.ptp(planes[:,0])),center_DEM_height_range_m=[float(routeplanes[:,0].min()),float(routeplanes[:,0].max())],moving_curve_radius_design='NOT_APPLICABLE: nativePolyline legs straight, velocity+accelerationzero atdirectionchange. RejectedSplineR.25/R.5designcriteria remain unchanged inhistoricalstages.',features=feature_report,sections=sections,historical_moderate_screens_descriptive=dict(slope=bool(slopes.max()<=12),relief=bool(np.ptp(planes[:,0])<=.08),feature_clearance=all(v['sampled_route_XY_clearance_min_capped_m']>=1 for v in feature_report.values())),no_physics=True,no_case_outcomes=True,limitation='Denseexactnativegeometry atsampledXY, not continuouscollision/forcecontact/motorfeasibility/traversalsuccess proof. Completepositionreference andcontinuousrecording include deliberatecornerpauses. Offlinegeometricroute selection notanonlineplanner orfutureterraininput tocontroller.')
 save(OUT/'report.json',report);save(OUT/'route_spec.json',path.spec());save(OUT/'sections.json',sections);np.savez_compressed(OUT/'exact_geometry_samples.npz',distance_m=distance,xy_m=xy,tangent=tan,leg_index=leg_index,DEM_height_m=routeplanes[:,0],route_facet_slope_deg=route_slopes,grade_along=along,grade_cross=cross,corridor_xy_m=corr,corridor_facet_slope_deg=slopes,**{n+'_corridor_height_above_DEM_m':v for n,v in feature_top.items()})
 fig,axs=plt.subplots(3,1,figsize=(15,10),sharex=True);axs[0].plot(distance,routeplanes[:,0]);axs[0].set_ylabel('NativeDEMheight(m)');axs[1].plot(distance,np.degrees(np.arctan(along)),label='alonggrade');axs[1].plot(distance,np.degrees(np.arctan(cross)),label='crossgrade');axs[1].legend(loc='upper right');axs[1].set_ylabel('Signedgrade(deg)')
 for n,v in route_feature.items():axs[2].plot(distance,v*1000,label=n)
 axs[2].legend(loc='upper right');axs[2].set(ylabel='FeatureaboveDEM(mm)',xlabel='Plannedarcdistance(m)')
 for ax in axs:
  for d in path.section_distance_breakpoints_m:ax.axvline(d,c='gray',ls=':',alpha=.5)
  ax.grid(alpha=.2)
 fig.suptitle('I114 broadnativePolyline tour: exactsampledgeometry, no physics yet');fig.tight_layout();fig.savefig(OUT/'scenic_exact_terrain_profile.png',dpi=160);plt.close(fig);verify();save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(json.dumps({k:v for k,v in report.items() if k not in ['route','native_route_spec','sections','world_options']},indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','contracts','run']);a=p.parse_args();{'register':register,'contracts':contracts,'run':execute}[a.action]()
