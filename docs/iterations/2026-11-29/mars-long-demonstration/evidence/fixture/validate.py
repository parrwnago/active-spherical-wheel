"""I114 frozen one-candidate route/map reduction before physics; retain every result."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,subprocess,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'registered_stage04';OUT=HERE/'validation_stage04'
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def module(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def register():
 from spherical_wheel.gazebo.mars import YARD
 source=[HERE/'settings.json',HERE/'terrain_route.py',HERE/'test_contracts.py',Path(__file__),ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py',ROOT/'src/spherical_wheel/offroad_experiments.py',ROOT/'results/tangent_heading_routes_20261127/runtime/fixture_stage01/map_preflight.py']
 inputs=[*sorted(p for p in YARD.rglob('*') if p.is_file()),HERE/'overview_registered_stage01/registration.json',HERE/'overview_stage01/report.json',ROOT/'generated/model_config.json']
 REG.mkdir(exist_ok=False)
 for p in source:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in source},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='ONE selected geometry candidate from registered fullmapoverview. Source/waypoints/speed/section labels frozen before own contracts/numeric map reductions. No physics/case outcomes/search. Historical moderate screens retained descriptively; native lava intersection intended stress and not automatic acceptance.'))
def verify():
 r=json.loads((REG/'registration.json').read_text())
 for n,v in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/n)==v,n
 return r
def contracts():
 verify();p=REG/'contracts_receipt.json';r=subprocess.run([sys.executable,str(HERE/'test_contracts.py')],cwd=ROOT,text=True,capture_output=True);save(p,dict(exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr,scope='Six unique reference-only contracts; no physics or fullrepository suite.'));print(r.stdout+r.stderr);raise SystemExit(r.returncode)
def feature_top(xy,triangles):
 """Exact highest vertical triangle intersection for sampledXY; no raster physics."""
 out=np.full(len(xy),-np.inf);lo=triangles[:,:,:2].min(axis=1);hi=triangles[:,:,:2].max(axis=1)
 for i,p in enumerate(xy):
  keep=np.all(lo<=p,axis=1)&np.all(hi>=p,axis=1)
  if not keep.any():continue
  tri=triangles[keep];a=tri[:,0,:2];u=tri[:,1,:2]-a;v=tri[:,2,:2]-a;delta=p-a;den=u[:,0]*v[:,1]-u[:,1]*v[:,0];ok=np.abs(den)>1e-15
  k=np.flatnonzero(ok)
  if not len(k):continue
  bu=(delta[k,0]*v[k,1]-delta[k,1]*v[k,0])/den[k];bv=(u[k,0]*delta[k,1]-u[k,1]*delta[k,0])/den[k];inside=(bu>=-1e-12)&(bv>=-1e-12)&(bu+bv<=1.+1e-12)
  if inside.any():
   k=k[inside];bu=bu[inside];bv=bv[inside];z=tri[k,0,2]+bu*(tri[k,1,2]-tri[k,0,2])+bv*(tri[k,2,2]-tri[k,0,2]);out[i]=float(z.max())
 return out
def execute():
 verify();f=module(HERE/'terrain_route.py','i114_staticfixture');path=f.make_route();s=f.SETTINGS
 receipt=json.loads((REG/'contracts_receipt.json').read_text());assert receipt['exit_code']==0
 from spherical_wheel.gazebo.mars import MarsYard,feature_triangles,write_dem_mesh,YARD
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 oldmap=module(ROOT/'results/tangent_heading_routes_20261127/runtime/fixture_stage01/map_preflight.py','i114_distance')
 OUT.mkdir(exist_ok=False);yard=MarsYard();features=feature_triangles();sample=f.samples(count=s['validation_route_samples'],corridor_count=s['validation_corridor_count']);xy=sample['xy_m'];t=sample['time_s'];distance=np.array([path._profile(x)[0] for x in t]);corr=sample['corridor_xy_m'];planes=np.array([yard.evaluate(x,y)[:3] for x,y in corr]);routeplanes=np.array([yard.evaluate(x,y)[:3] for x,y in xy]);slopes=np.degrees(np.arctan(np.linalg.norm(planes[:,1:],axis=1)));tan=sample['tangent'];grad=routeplanes[:,1:];along=np.sum(tan*grad,axis=1);cross=np.sum(np.column_stack([-tan[:,1],tan[:,0]])*grad,axis=1)
 lo,hi=xy.min(axis=0)-1.,xy.max(axis=0)+1.;feature_reports={};tops={};clearances={}
 for n,tri in features.items():
  keep=np.all(tri[:,:,:2].max(axis=1)>=lo,axis=1)&np.all(tri[:,:,:2].min(axis=1)<=hi,axis=1);near=tri[keep]
  clearance=oldmap.triangle_xy_distance(xy,near[:,:,:2]) if len(near) else np.ones(len(xy));top=feature_top(xy,near);above=np.where(np.isfinite(top),np.maximum(top-routeplanes[:,0],0.),0.)
  tops[n]=above;clearances[n]=np.minimum(clearance,1.)
  feature_reports[n]=dict(nearby_triangles=len(near),minimum_sampled_XY_clearance_m=float(clearance.min()),start_XY_clearance_m=float(min(clearance[0],1.)),sampled_above_DEM_max_m=float(above.max()),sampled_route_length_above_1cm_m=float(np.trapz((above>.01).astype(float),distance)),qualification='Exact verticaltriangle intersection at sampled routeXY; XYclearance is2Dprojection andincludes buriedtriangles. No traction/contact/dynamicguarantee.')
 sigma=path._sigma;d1=path.curve(sigma,1);d2=path.curve(sigma,2);norm=np.linalg.norm(d1,axis=1);curvature=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/norm**3
 mesh=OUT/'marsyard2021_dem.obj';write_dem_mesh(yard,mesh);assets={str(p.relative_to(ROOT)):bind(p) for p in YARD.rglob('*') if p.is_file()};expected={'mars':dict(**bind(mesh),cell_m=yard.spacing,native_backend='marsyard2021_dem',source_assets=assets)}
 metadata=HERE/'mesh_expectations.json'
 if metadata.exists():
  if json.loads(metadata.read_text())!=expected:raise AssertionError('Existing native mesh metadata differs; never overwrite historical evidence')
 else:save(metadata,expected)
 screens=s['historical_moderate_screens'];checks=dict(corridor_within_dem=bool(np.all(abs(corr)<=yard.size/2)),positive_regular_spline=bool(norm.min()>1e-6),spec_roundtrip=f.route_from_spec(path.spec()).spec()==path.spec(),start_feature_XY_clearance_20cm=all(v['start_XY_clearance_m']>=.2 for v in feature_reports.values()))
 sections=[]
 for k,label in enumerate(s['section_labels']):
  a,b=path.section_distance_breakpoints_m[k:k+2];mask=(distance>=a)&(distance<=b);indices=np.flatnonzero(mask);sections.append(dict(index=k,label=label,distance_m=[float(a),float(b)],time_s=[float(t[indices[0]]),float(t[indices[-1]])],height_range_m=[float(routeplanes[mask,0].min()),float(routeplanes[mask,0].max())],facet_slope_max_deg=float(np.degrees(np.arctan(np.linalg.norm(grad[mask],axis=1))).max()),along_grade_deg=[float(np.degrees(np.arctan(along[mask])).min()),float(np.degrees(np.arctan(along[mask])).max())],cross_grade_deg=[float(np.degrees(np.arctan(cross[mask])).min()),float(np.degrees(np.arctan(cross[mask])).max())],feature_height_max_m={n:float(v[mask].max()) for n,v in tops.items()}))
 report=dict(iteration='I-114',route=path.spec(),site=f.site_spec(),world_options=f.world_options(),checks=checks,dem_bounds_xy_m=[-23.5,23.5,-23.5,23.5],route_bounds_xy_m=[*xy.min(axis=0),*xy.max(axis=0)],route_height_range_m=[float(routeplanes[:,0].min()),float(routeplanes[:,0].max())],corridor_height_relief_m=float(np.ptp(planes[:,0])),corridor_facet_slope_deg=dict(max=float(slopes.max()),p95=float(np.percentile(slopes,95))),route_along_grade_deg=[float(np.degrees(np.arctan(along)).min()),float(np.degrees(np.arctan(along)).max())],route_cross_grade_deg=[float(np.degrees(np.arctan(cross)).min()),float(np.degrees(np.arctan(cross)).max())],sampled_minimum_spline_parameter_speed=float(norm.min()),sampled_minimum_radius_m=float(1/curvature.max()),maximum_reference_speed_m_s=float(np.linalg.norm(sample['velocity_m_s'],axis=1).max()),maximum_reference_acceleration_m_s2=float(np.linalg.norm(sample['acceleration_m_s2'],axis=1).max()),historical_moderate_screen_passed=dict(slope=bool(slopes.max()<=screens['maximum_corridor_facet_slope_deg']),relief=bool(np.ptp(planes[:,0])<=screens['maximum_corridor_total_height_relief_m']),feature_clearance=all(v['minimum_sampled_XY_clearance_m']>=screens['minimum_route_feature_xy_clearance_m'] for v in feature_reports.values())),features=feature_reports,sections=sections,no_physics=True,no_case_outcomes_read=True,qualification='ONE staticcandidate, not a complete allterrain or actuation feasibilitycertificate. Nativefeatures are physicallyloaded, not onlineheight queries. ExistingSplinePath has40000-point numerical arc-length lookup; v/a are curve/profile derivatives, inverse arclength approximate.')
 # Numpy scalar values only for bounds above.
 report['route_bounds_xy_m']=[float(v) for v in report['route_bounds_xy_m']]
 save(OUT/'report.json',report);save(OUT/'route_spec.json',path.spec());save(OUT/'sections.json',sections)
 np.savez_compressed(OUT/'map_samples.npz',**sample,distance_m=distance,height_m=routeplanes[:,0],along_grade=along,cross_grade=cross,**{n+'_height_above_dem_m':v for n,v in tops.items()},**{n+'_clearance_lower_bound_m':v for n,v in clearances.items()})
 fig,axs=plt.subplots(1,2,figsize=(14,7));ext=[-23.5,23.5,-23.5,23.5]
 for ax in axs:ax.imshow(yard.heights,extent=ext,origin='upper',cmap='terrain');ax.plot(xy[:,0],xy[:,1],'-',c='red',lw=2);ax.plot(xy[0,0],xy[0,1],'wo');ax.plot(xy[-1,0],xy[-1,1],'ws');ax.set(xlabel='WorldX(m)',ylabel='WorldY(m)',aspect='equal');ax.grid(alpha=.2)
 for n,tri in features.items():
  center=tri.mean(axis=1);step=max(1,len(center)//10000)
  for ax in axs:ax.scatter(center[::step,0],center[::step,1],s=.5,c={'lava':'magenta','rocks_big':'cyan','rocks_medium':'green'}[n],alpha=.4)
 for k,p in enumerate(path.waypoints):axs[1].annotate(str(k),p,xytext=(5,5),textcoords='offset points',fontsize=10,color='black',bbox=dict(facecolor='white',alpha=.8,edgecolor='none'))
 axs[0].set_title('Fullnative47×47m Marsmap and fixedlongtour');axs[1].set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),title=f'Routezoom: waypoint0start,{len(path.waypoints)-1}goal; nophysicaloutcomes');fig.tight_layout();fig.savefig(OUT/'mars_long_route_map.png',dpi=180);plt.close(fig)
 fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True);axs[0].plot(distance,routeplanes[:,0]);axs[0].set_ylabel('DEMheight(m)');axs[1].plot(distance,np.degrees(np.arctan(along)),label='alonggrade');axs[1].plot(distance,np.degrees(np.arctan(cross)),label='crossgrade');axs[1].legend();axs[1].set_ylabel('Signedgrade(deg)')
 for n,v in tops.items():axs[2].plot(distance,v*1000,label=n)
 axs[2].legend();axs[2].set(ylabel='NativefeatureaboveDEM(mm)',xlabel='Plannedarcdistance(m)')
 for ax in axs:
  for d in path.section_distance_breakpoints_m:ax.axvline(d,c='gray',ls=':',alpha=.5)
  ax.grid(alpha=.2)
 fig.suptitle('I114 staticgeometry only: no physics or guarantee of traversal');fig.tight_layout();fig.savefig(OUT/'mars_long_terrain_profile.png',dpi=160);plt.close(fig)
 verify();save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(json.dumps(report,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','contracts','run']);a=p.parse_args();{'register':register,'contracts':contracts,'run':execute}[a.action]()
