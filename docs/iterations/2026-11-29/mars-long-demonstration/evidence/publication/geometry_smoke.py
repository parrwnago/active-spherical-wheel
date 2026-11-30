"""I114 renderer-only full-native-geometry cost check using an OLD I113 pose."""
from pathlib import Path
from unittest.mock import patch
import argparse, json, os, sys, time
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'evaluation'))
import common as io

def main(output):
    import mujoco,imageio.v2 as imageio
    from spherical_wheel import offroad_view as viewer
    from spherical_wheel.gazebo.mars import MarsYard
    old=io.module(io.ROOT/'results/baseline_demonstration_suite_20261129/publication/render.py','i114_smoke_exact_physical_display')
    fixture=old.module(old.FIXTURE,'i114_smoke_old_mesh_reader')
    case=io.ROOT/'results/baseline_demonstration_suite_20261129/campaign/mars_straight_N'
    ground=json.loads((case/'ground_verification_before_episode.json').read_text())
    physical=Path(ground['world_info']['dem_mesh'])
    inputs=[Path(__file__),io.BASE/'evaluation/common.py',case/'precision.npz',case/'ground_verification_before_episode.json',case/'workspace/gazebo/mirror/model_config.json',physical,io.ROOT/'results/baseline_demonstration_suite_20261129/publication/render.py']
    out=output.resolve();out.mkdir(parents=True,exist_ok=False)
    io.save(out/'registered_before_old_pose_read.json',dict(iteration='I-114',inputs={str(path.relative_to(io.ROOT)):io.bind(path) for path in inputs},scope='Display benchmark uses originalOLDI113Mars pose in itsoriginalworldposition. No I114 reference/physicalstate/output, no simulation or rollout outcome. Compare exactphysicaltopfullDEM against8m-paddedcrop onlyforrendercost, notcontrollerchanges.'))
    p=io.arrays(case/'precision.npz');q=p['exact_qpos'][0]
    config=json.loads((case/'workspace/gazebo/mirror/model_config.json').read_text())
    terrain=MarsYard()
    results={}
    def forbidden(*args,**kwargs):raise AssertionError('Smoke attempted dynamics stepping')
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        for label,bounds in [('full',(-23.5,23.5,-23.5,23.5)),('padding8m',(q[0]-8,q[0]+8,q[1]-8,q[1]+8))]:
            start=time.perf_counter()
            plant,proof=old.scene(config,'mars',terrain,physical,bounds,out/('scene_'+label),fixture)
            plant.model.vis.global_.offwidth=max(1560,plant.model.vis.global_.offwidth)
            plant.model.vis.global_.offheight=max(810,plant.model.vis.global_.offheight)
            renderer=mujoco.Renderer(plant.model,width=1560,height=810)
            option=mujoco.MjvOption();option.geomgroup[3:]=0
            camera=viewer._camera(q[:3]+[0,0,.12],-120.,-25.,3.)
            plant.data.qpos[:]=q;plant.data.qvel[:]=0;plant._forward()
            renderer.update_scene(plant.data,camera=camera,scene_option=option)
            renderer.render()
            build=time.perf_counter()-start
            costs=[]
            for _ in range(5):
                begin=time.perf_counter();renderer.update_scene(plant.data,camera=camera,scene_option=option);pixels=renderer.render();costs.append(time.perf_counter()-begin)
            imageio.imwrite(out/(label+'_old_pose.png'),pixels)
            renderer.close()
            results[label]=dict(build_and_first_frame_wall_s=build,render_wall_s=costs,median_render_wall_s=float(np.median(costs)),geometry=proof)
    for path in inputs:
        assert io.bind(path)==json.loads((out/'registered_before_old_pose_read.json').read_text())['inputs'][str(path.relative_to(io.ROOT))]
    io.save(out/'report.json',dict(iteration='I-114',passed=True,scope='No newphysics or I114caseoutcomes. Oldpose only; exactnativefaces/vertices/features preserved.',results=results))
    io.save(out/'artifact_manifest.json',{path.name:io.bind(path) for path in out.iterdir() if path.is_file()})
    print(json.dumps({label:{key:value for key,value in row.items() if key!='geometry'} for label,row in results.items()}))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=HERE/'geometry_smoke_stage02')
    main(parser.parse_args().output)
