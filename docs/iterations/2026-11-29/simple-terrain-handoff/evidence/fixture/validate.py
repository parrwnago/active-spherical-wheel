"""I109 static analytic/mesh/model checks. No Gazebo server or dynamics steps."""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import traceback
import xml.etree.ElementTree as ET
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def save(p,v):
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(v,indent=2,sort_keys=True,allow_nan=False)+'\n')


def audit_json(v):
    return {key:(None if isinstance(value,float) and not np.isfinite(value) else value)
            for key,value in v.items()}


def run(output):
    output.mkdir(parents=True,exist_ok=False)
    sources=[HERE/'terrain_route.py',HERE/'settings.json',Path(__file__)]
    sources+=sorted((ROOT/'src/spherical_wheel').rglob('*.py'))
    sources+=[ROOT/'config/model.yaml']
    binding={str(p.relative_to(ROOT)):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sources}
    save(output/'registered_before_geometry.json',dict(iteration='I-109',source=binding,
        physical_episodes=0,scope='Static exactprofile, sampledfaceterror and modelcompile only; no GazeboSim construction, server step, motor episode or contact-solver query.'))
    for p in [HERE/'terrain_route.py',HERE/'settings.json',Path(__file__)]:
        shutil.copy2(p,output/p.name)
    try:
        spec=importlib.util.spec_from_file_location('i109_static_fixture',HERE/'terrain_route.py')
        fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)
        from spherical_wheel.model import load_config
        from spherical_wheel.offroad import build_offroad_model
        from spherical_wheel.terrain import Terrain
        from spherical_wheel.gazebo.worlds import write_world
        import mujoco
        config=load_config();radius=config['geometry']['sphere_radius_m'];mu=config['contact']['friction'][0]
        settings=fixture.SETTINGS;tol=settings['validation'];route=fixture.make_route()
        checks={};records={}
        route_times=np.linspace(0,settings['total_duration_s'],6501)
        route_values=np.array([[*route(t)[0],*route(t)[1],*route(t)[2]] for t in route_times])
        checks['route_fixed_endpoints_and_clock']=bool(np.array_equal(route(0.)[0],[0.,0.]) and
            np.array_equal(route(settings['planned_stop_s'])[0],[1.2,0.]) and
            np.array_equal(route(settings['total_duration_s'])[0],[1.2,0.]) and
            np.array_equal(route(0.)[1],np.zeros(2)) and np.array_equal(route(settings['planned_stop_s'])[1],np.zeros(2)) and
            route.cruise_speed_m_s==.06)
        checks['route_stays_on_centerline']=bool(np.max(abs(route_values[:,1]))==0.)
        checks['all_maps_same_mesh_options']=fixture.world_options()['ground']=='mesh'
        for map_id in fixture.FIXTURE_IDS:
            terrain=fixture.make_terrain(map_id);roundtrip=fixture.terrain_from_spec(terrain.spec())
            points=np.array([[x,y] for x in np.r_[np.linspace(0,1.2,49),fixture.PROFILE_KNOTS]
                             for y in [-.15,0.,.15]])
            actual=np.array([terrain.evaluate(*p) for p in points]);restored=np.array([roundtrip.evaluate(*p) for p in points])
            checks[map_id+'_exact_spec_roundtrip']=bool(np.array_equal(actual,restored))
            if map_id!='flat':
                try:Terrain.from_spec(terrain.spec())
                except ValueError:checks[map_id+'_generic_spec_fails_loudly']=True
                else:checks[map_id+'_generic_spec_fails_loudly']=False
            epsilon=1e-6;gradient_error=[];hessian_error=[]
            for x,y in points:
                v=terrain.evaluate(x,y);xp=terrain.evaluate(x+epsilon,y);xm=terrain.evaluate(x-epsilon,y)
                yp=terrain.evaluate(x,y+epsilon);ym=terrain.evaluate(x,y-epsilon)
                gradient_error.extend(abs(np.array([(xp[0]-xm[0]),(yp[0]-ym[0])])/(2*epsilon)-v[1:3]))
                finite=np.array([[(xp[1]-xm[1]),(yp[1]-ym[1])],[(xp[2]-xm[2]),(yp[2]-ym[2])]])/(2*epsilon)
                analytic=np.array([[v[3],v[4]],[v[4],v[5]]]);hessian_error.extend(abs(finite-analytic).ravel())
            checks[map_id+'_analytic_derivatives']=bool(max(gradient_error)<1e-7 and max(hessian_error)<5e-5)
            outer=np.array([terrain.evaluate(x,y) for x in [-.2,.0,.2,1.,1.2,1.4] for y in [-.15,0.,.15]])
            checks[map_id+'_exact_flat_approach_exit_normals']=bool(np.max(abs(outer[:,1:]))==0.)
            closest_error=[]
            for x in np.linspace(0,1.2,49):
                p=np.array([x,0.,terrain.height(x,0.)]);n=terrain.normal_at(x,0.)
                nearest,normal,distance=terrain.closest_point(p+radius*n)
                closest_error.append(max(float(np.linalg.norm(nearest-p)),float(np.linalg.norm(normal-n)),abs(distance-radius)))
            checks[map_id+'_analytic_closest_point_geometry']=max(closest_error)<1e-9
            normals=np.array([terrain.normal_at(*p) for p in points]);normal_error=float(np.max(abs(np.linalg.norm(normals,axis=1)-1.)))
            checks[map_id+'_unit_normals']=normal_error<tol['normal_unit_tolerance']
            checks[map_id+'_constant_nominal_friction']=all(terrain.friction(*p,mu)==mu for p in points)
            world_dir=output/'worlds'/map_id
            world=write_world(world_dir,config,ground='mesh',terrain=terrain,cell_m=settings['mesh_cell_m'],
                mesh_bounds=fixture.PHYSICAL_MESH_BOUNDS,name='i109_'+map_id,scene_broadcaster=False)
            info=json.loads((world_dir/'world_info.json').read_text());mesh=Path(info['mesh'])
            vertices,faces,_=fixture.read_obj_mesh(mesh)
            heights=np.array([terrain.height(*p[:2]) for p in vertices]);vertex_error=float(np.max(abs(vertices[:,2]-heights)))
            checks[map_id+'_mesh_vertex_samples']=vertex_error<=tol['vertex_height_tolerance_m']
            triangles=vertices[faces]
            lower=np.min(triangles[:,:,:2],axis=1);upper=np.max(triangles[:,:,:2],axis=1)
            select=(lower[:,0]<=1.2)&(upper[:,0]>=0.)&(lower[:,1]<=.15)&(upper[:,1]>=-.15)
            triangles=triangles[select]
            face_normal=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
            face_normal/=np.linalg.norm(face_normal,axis=1,keepdims=True)
            bary=np.array([[1,0,0],[0,1,0],[0,0,1],[.5,.5,0],[0,.5,.5],[.5,0,.5],[1/3,1/3,1/3]])
            sample=np.einsum('ij,fjk->fik',bary,triangles)
            repeated=np.repeat(face_normal[:,None,:],len(bary),axis=1)
            inside=(sample[:,:,0]>=-1e-12)&(sample[:,:,0]<=1.2+1e-12)&(abs(sample[:,:,1])<=.15+1e-12)
            sample,repeated=sample[inside],repeated[inside]
            analytic_h=np.array([terrain.height(*p[:2]) for p in sample])
            analytic_n=np.array([terrain.normal_at(*p[:2]) for p in sample])
            facet_height=float(np.max(abs(sample[:,2]-analytic_h)))
            facet_angle=float(np.degrees(np.arccos(np.clip(np.sum(repeated*analytic_n,axis=1),-1.,1.))).max())
            checks[map_id+'_sampled_corridor_facet_height']=facet_height<=tol['corridor_facet_center_height_tolerance_m']
            checks[map_id+'_sampled_corridor_facet_normal']=facet_angle<=tol['corridor_facet_normal_tolerance_deg']
            root=ET.parse(world).getroot();ground=root.find("./world/model[@name='ground']/link")
            physical_uri=ground.find('./collision/geometry/mesh/uri').text
            visual_uri=ground.find('./visual/geometry/mesh/uri').text
            physical_mu=float(ground.find('./collision/surface/friction/ode/mu').text)
            checks[map_id+'_same_physical_visual_mesh']=physical_uri==visual_uri==str(mesh)
            checks[map_id+'_world_same_analytic_spec_and_friction']=info['terrain']==terrain.spec() and physical_mu==mu
            model_path,_=build_offroad_model(config,terrain,output/'mirror_models'/map_id,visual_bounds=fixture.VISUAL_BOUNDS)
            model=mujoco.MjModel.from_xml_path(str(model_path))
            floor=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
            shell=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'shell_A_smooth')
            checks[map_id+'_compiled_mirror_radius_and_friction']=bool(model.geom_user[shell,4]==radius and model.geom_friction[floor,0]==mu)
            corridor_audit=terrain.audit((0.,1.2,-.15,.15),radius,samples=tol['curvature_samples_per_axis'])
            whole_audit=terrain.audit(fixture.PHYSICAL_MESH_BOUNDS,radius,samples=tol['curvature_samples_per_axis'])
            checks[map_id+'_sampled_corridor_curvature_margin']=corridor_audit['single_contact_valid']
            records[map_id]=dict(terrain=terrain.spec(),world=str(world.relative_to(ROOT)),mesh=str(mesh.relative_to(ROOT)),
                physical_mesh_bounds_m=info['bounds'],mesh_cell_m=info['cell_m'],mesh_vertices=len(vertices),mesh_faces=len(faces),
                nominal_friction=mu,vertex_height_error_m=vertex_error,sampled_corridor_facet_height_error_m=facet_height,
                sampled_corridor_facet_normal_error_deg=facet_angle,sampled_facet_points=len(sample),
                analytic_derivative_max_errors=dict(gradient=max(gradient_error),hessian=max(hessian_error)),
                analytic_closest_point_max_error=max(closest_error),normal_unit_max_error=normal_error,
                corridor_curvature_audit=audit_json(corridor_audit),whole_mesh_curvature_audit=audit_json(whole_audit),
                curvature_scope='Sampled analytic geometry, not a proof of exactly one solved physical contact. Broader mesh may fail single-contact radius margin outside the intended corridor.')
        report=dict(iteration='I-109',physical_episodes=0,model_compile_only=True,
            route=route.spec(),world_options=fixture.world_options(),settings=settings,
            checks=checks,passed=all(checks.values()),fixtures=records,
            qualification='Mesh vertex heights are rounded source samples; facet values/normals differ from the analytic mirror. Error maxima are sampled at triangle vertices/edge midpoints/centroids within route corridor, not continuous certified bounds. Gazebo collision depth checks remain a later setup check.',
            source_unchanged=all(sha(ROOT/name)==d['sha256'] for name,d in binding.items()))
        save(output/'report.json',report)
        if not report['passed'] or not report['source_unchanged']:
            raise AssertionError('Static fixture validation failed; retain this stage and correct explicitly')
        save(output/'artifact_manifest.json',{str(p.relative_to(output)):dict(bytes=p.stat().st_size,sha256=sha(p))
            for p in sorted(output.rglob('*')) if p.is_file()})
        print(json.dumps(dict(passed=True,physical_episodes=0,checks=checks,
            errors={k:{n:v for n,v in value.items() if n.endswith('error_m') or n.endswith('error_deg')} for k,value in records.items()}),indent=2))
    except BaseException:
        save(output/'failure.json',dict(traceback=traceback.format_exc(),physical_episodes=0))
        raise


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    run(parser.parse_args().output.resolve())
