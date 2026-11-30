"""I113 registered map/route-only geometry validation, never Gazebo/controller."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'registered_stage01/registration.json';OUT=HERE/'validation_stage01'
def module(p,name):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
f=module(HERE/'terrain_route.py','i113_fixture_validation')

def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as s:
  for block in iter(lambda:s.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def save(p,x):
 with p.open('x') as s:json.dump(x,s,indent=2,sort_keys=True,allow_nan=False);s.write('\n')
def register():
 from spherical_wheel.gazebo.mars import YARD
 source=[HERE/'terrain_route.py',HERE/'settings.json',HERE/'test_contracts.py',Path(__file__),f.I109,f.I109.parent/'settings.json',f.I109.parent/'mesh_contract.py',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py',ROOT/'src/spherical_wheel/offroad_experiments.py',ROOT/'results/tangent_heading_routes_20261127/runtime/fixture_stage01/map_preflight.py']
 inputs=[f.I109.parent/'mesh_expectations.json',*sorted(p for p in YARD.rglob('*') if p.is_file())]
 old=json.loads((f.I109.parent/'mesh_expectations.json').read_text())
 for name in ['flat','bank']:
  paths=list((f.I109.parent/'validation_stage01/worlds'/name).glob('*.obj'));assert len(paths)==1;inputs.extend(paths)
 REG.parent.mkdir(exist_ok=False)
 for p in source:
  target=REG.parent/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
 save(REG,dict(iteration='I-113',sources={str(p.relative_to(ROOT)):bind(p) for p in source},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},settings=f.SETTINGS,geometry_reductions_not_started=True,no_case_outcomes_read=True,no_physics=True,scope='Fixed route/site geometry only; roughness screens descriptive, every result retained. No site/route/threshold search from performance. Start clearance0.20m is conservative XY review flag, not full3D collision certification.'))
 print(json.dumps(dict(registration=str(REG),sources=len(source),inputs=len(inputs),map_arrays_opened=False)))
def verify(r):
 for name,b in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/name)==b,name

def execute():
 r=json.loads(REG.read_text());verify(r);OUT.mkdir(exist_ok=False)
 from spherical_wheel.gazebo.mars import feature_triangles,write_dem_mesh,YARD
 oldmap=module(ROOT/'results/tangent_heading_routes_20261127/runtime/fixture_stage01/map_preflight.py','i113_trusted_triangle_distance')
 report={};expected=f.expected_simple_meshes();mars=f.make_terrain('mars');features=feature_triangles();mesh=OUT/'marsyard2021_dem.obj';write_dem_mesh(mars,mesh)
 sourceassets={str(p.relative_to(ROOT)):bind(p) for p in sorted(YARD.rglob('*')) if p.is_file()};expected['mars']=dict(**bind(mesh),cell_m=mars.spacing,native_backend='marsyard2021_dem',source_assets=sourceassets,scope='Native DEM samples/triangulation, original unresampled coordinates; featureOBJposes remain native90deg yaw with medium−.03mZ.')
 for terrain_id in f.TERRAIN_IDS:
  terrain=mars if terrain_id=='mars' else f.make_terrain(terrain_id)
  for route_id in f.ROUTE_IDS:
   route=f.make_route(route_id,terrain_id);sample=f.samples(route_id,terrain_id);xy=sample['xy_m'];corridor=sample['corridor_xy_m'];planes=np.asarray([terrain.evaluate(x,y)[:3] for x,y in corridor]);routeplanes=np.asarray([terrain.evaluate(x,y)[:3] for x,y in xy]);slopes=np.degrees(np.arctan(np.linalg.norm(planes[:,1:],axis=1)));features_summary={};clearance=1.;startclearance=1.
   if terrain_id=='mars':
    lower,upper=xy.min(axis=0)-1.,xy.max(axis=0)+1.
    for name,triangles in features.items():
     tri=triangles[:,:,:2];keep=np.all(tri.max(axis=1)>=lower,axis=1)&np.all(tri.min(axis=1)<=upper,axis=1);distance=oldmap.triangle_xy_distance(xy,tri[keep]) if keep.any() else np.ones(len(xy));minimum=min(float(distance.min()),1.);start=min(float(distance[0]),1.);clearance=min(clearance,minimum);startclearance=min(startclearance,start);features_summary[name]=dict(total_triangles=len(tri),nearby_triangles=int(keep.sum()),sampled_route_XY_clearance_lower_bound_m=minimum,start_XY_clearance_lower_bound_m=start,capped_at_m=1.)
    coverage=bool(np.all(abs(corridor)<=mars.size/2));screens=f.SETTINGS['mars_historical_roughness_screens'];rough=dict(slope=float(slopes.max())<=screens['maximum_corridor_facet_slope_deg'],relief=float(np.ptp(planes[:,0]))<=screens['maximum_corridor_total_height_relief_m'],feature_clearance=clearance>=screens['minimum_route_feature_xy_clearance_m'])
   else:
    x0,x1,y0,y1=f.SETTINGS['local_physical_mesh_bounds_m'];coverage=bool(np.all((corridor[:,0]>=x0)&(corridor[:,0]<=x1)&(corridor[:,1]>=y0)&(corridor[:,1]<=y1)));rough={}
   spec=route.spec();restored=f.route_from_spec(spec,route_id,terrain_id);roundtrip=all(np.array_equal(a,b) for t in [0.,1.,1.+route.duration_s*.37,route.total_duration_s] for a,b in zip(route(t),restored(t)))
   row=dict(route=spec,site=f.site_spec(terrain_id),coverage=coverage,start_feature_clearance_review_passed=startclearance>=f.SETTINGS['start_feature_clearance_review_floor_m'],start_feature_clearance_lower_bound_m=startclearance,world_options=f.world_options(terrain_id),spec_roundtrip_exact=roundtrip,reference_speed_sampled_max_m_s=float(np.linalg.norm(sample['velocity_m_s'],axis=1).max()),reference_acceleration_sampled_max_m_s2=float(np.linalg.norm(sample['acceleration_m_s2'],axis=1).max()),sampled_length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),corridor_relief_m=float(np.ptp(planes[:,0])),corridor_facet_slope_max_deg=float(slopes.max()),route_height_range_m=[float(routeplanes[:,0].min()),float(routeplanes[:,0].max())],roughness_screens_descriptive=rough,features=features_summary,limitations=['Sampled route/circumference corridor, not continuous terrain or collision safety certificate.','Native Mars features included inphysicalworld but analytic height/normal queries cover DEM only.','Known map used only as offline fixture, no online map/camera/controller inputs.'])
   if hasattr(route,'derivative_certificate'):row['global_reference_bounds']=route.derivative_certificate()
   report[terrain_id+'_'+route_id]=row
 for name in ['flat','bank']:
  physical=list((f.I109.parent/'validation_stage01/worlds'/name).glob('*.obj'))[0];assert bind(physical)['sha256']==expected[name]['sha256'];expected[name]['registered_existing_mesh']=str(physical.relative_to(ROOT))
 save(HERE/'mesh_expectations.json',expected)
 verify(r);save(OUT/'report.json',dict(iteration='I-113',cases=report,no_physics=True,no_case_outcomes_read=True,no_site_search=True,all_coverage=all(x['coverage'] for x in report.values()),all_start_clearance_review_flags=all(x['start_feature_clearance_review_passed'] for x in report.values()),all_spec_roundtrip_exact=all(x['spec_roundtrip_exact'] for x in report.values()),source_assets_unchanged=True,mesh_expectations=bind(HERE/'mesh_expectations.json'),roughness_screen_policy=f.SETTINGS['screen_policy']))
 save(OUT/'artifact_manifest.json',{str(p.relative_to(OUT)):bind(p) for p in OUT.rglob('*') if p.is_file()});print(json.dumps({k:dict(coverage=v['coverage'],start_clearance=v['start_feature_clearance_lower_bound_m'],relief=v['corridor_relief_m'],slope=v['corridor_facet_slope_max_deg'],rough=v['roughness_screens_descriptive']) for k,v in report.items()},indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','run']);a=p.parse_args();register() if a.action=='register' else execute()
