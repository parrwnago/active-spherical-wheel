"""Static composed poster check: old I113 pose plus new planned map, no I114 run."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import json,os,sys
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE));sys.path.insert(0,str(HERE.parent/'evaluation'))
import common as io
import render
from layout import MapCanvas,camera_azimuth,landmarks_for_line

def main():
    import mujoco,imageio.v2 as imageio
    from PIL import Image,ImageDraw
    from spherical_wheel import offroad_view as viewer
    from spherical_wheel.gazebo.mars import MarsYard
    out=HERE/'composed_smoke_stage01';out.mkdir(parents=True,exist_ok=False)
    old=io.ROOT/'results/baseline_demonstration_suite_20261129'
    case=old/'campaign/mars_straight_N'
    cached=HERE/'geometry_smoke_stage02/scene_full/robot/replay.xml'
    inputs=[Path(__file__),HERE/'render.py',HERE/'layout.py',HERE/'plan.json',io.BASE/'evaluation/definitions.json',io.BASE/'fixture/terrain_route.py',io.BASE/'fixture/settings.json',case/'precision.npz',old/'evaluation/straight_stage01/signals.npz',cached]
    io.save(out/'registered_before_old_pose_read.json',dict(iteration='I-114',inputs={str(path.relative_to(io.ROOT)):io.bind(path) for path in inputs},scope='StaticcompositionONLY. OriginalOLDI113pose remains atoriginalworldposition, combinedwithnewplannedroute/map forlayout. Diagnostic overlays areNOT I114controller/estimator/results. No newcase arrays orphysics. Fullnativegeometry cache exactlyfrom prior displaybenchmark.'))
    for path in inputs:
        if path.suffix in ['.py','.json']:
            import shutil
            target=out/'source'/path.relative_to(io.ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
    fixture=io.module(io.BASE/'fixture/terrain_route.py','i114_composed_static_fixture');path=fixture.make_route('long','mars')
    d=json.loads((io.BASE/'evaluation/definitions.json').read_text());plan=json.loads((HERE/'plan.json').read_text())
    keys=['time_s','exact_qpos','exact_reference_xy','truth_patch_loads_N','exact_estimated_support_loads_N','exact_requested','exact_applied']
    p={key:value[:1].copy() for key,value in io.arrays(case/'precision.npz',keys=keys).items()}
    source=io.arrays(old/'evaluation/straight_stage01/signals.npz')
    s={name.split('__',1)[1]:value[:1].copy() for name,value in source.items() if name.startswith('mars_straight_N__')}
    q=p['exact_qpos'];line=np.asarray(path.waypoints);projection=io.module(io.BASE/'evaluation/nearest.py','i114_smoke_exact_projection').project(q[:,:2],line)
    reference=np.asarray(path(0.)[0]);goal=np.asarray(path(path.planned_stop_s)[0]);tangent=fixture.phase_tangent(path,0.);error=q[:,:2]-reference
    s.update(path_xy=line,timed_error_m=np.linalg.norm(error,axis=1),geometric_error_m=projection['distance_m'],goal_distance_m=np.linalg.norm(q[:,:2]-goal,axis=1),signed_cross_m=error[:,1]*tangent[0]-error[:,0]*tangent[1],signed_along_clock_m=np.sum(error*tangent,axis=1))
    p['exact_reference_xy'][:]=reference
    terrain=MarsYard();model=mujoco.MjModel.from_xml_path(str(cached));model.vis.global_.offwidth=render.GLW;model.vis.global_.offheight=render.GLH;data=mujoco.MjData(model)
    plant=SimpleNamespace(model=model,data=data,terrain=terrain,_forward=lambda:mujoco.mj_forward(model,data))
    nativeheight=terrain.height(*q[0,:2])
    run=dict(time=p['time_s'],qpos=q,height=np.array([nativeheight]),planned_xyz=np.asarray([[x,y,terrain.height(x,y)+.01] for x,y in line]),signals=s,precision=p,
        camera_azimuth=camera_azimuth(line,projection['segment'],actual_xy=q[:,:2],landmark_by_vertex=landmarks_for_line(line,plan['scenic_landmarks'])))
    option=mujoco.MjvOption();option.geomgroup[3:]=0
    camera=viewer._camera(q[0,:3],0,plan['camera_full_elevation_deg'],plan['camera_full_distance_m'])
    renderer=mujoco.Renderer(model,width=render.GLW,height=render.GLH)
    def forbidden(*args,**kwargs):raise AssertionError('Staticcomposition attempted dynamics integration')
    try:
        with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
            pixels=render.draw_scene(plant,renderer,run,0,camera,option,viewer,plan,'full')
            frame=render.compose(pixels,0,run,MapCanvas(terrain,line),fixture,path,'full',2.,'UNTESTED — STATIC CHECK')
    finally:renderer.close()
    image=Image.fromarray(frame);draw=ImageDraw.Draw(image);draw.rectangle((0,0,2159,89),fill=(65,17,20))
    draw.text((18,12),'STATIC DISPLAY CHECK — OLD I113 recorded pose + final59m planned map; NO I114 SIMULATION RESULT',font=render.helper.old.textfont(26),fill='white')
    draw.text((18,53),'Original old pose/world position. Numbers are diagnostic overlays for composition only; no plant dynamics advanced.',font=render.helper.old.textfont(20),fill=(240,210,210))
    image.save(out/'poster_layout_old_pose.png')
    for name,expected in json.loads((out/'registered_before_old_pose_read.json').read_text())['inputs'].items():assert io.bind(io.ROOT/name)==expected,name
    io.save(out/'report.json',dict(iteration='I-114',passed=True,no_new_physics=True,no_I114_case_arrays=True,scope='Staticoldpose composition withfullphysicalnativegeometry/map andlandmarkcamera; newtour performance remains untested.',png=io.bind(out/'poster_layout_old_pose.png'),camera_azimuth_deg=float(camera.azimuth)))
    io.save(out/'artifact_manifest.json',{p.name:io.bind(p) for p in out.iterdir() if p.is_file()})
    print(str(out/'poster_layout_old_pose.png'))

if __name__=='__main__':main()
