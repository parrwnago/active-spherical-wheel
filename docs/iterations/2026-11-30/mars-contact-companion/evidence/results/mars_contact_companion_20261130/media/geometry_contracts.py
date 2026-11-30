"""Meaningful display contracts: native raster projection, rigid frame, no integration."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import argparse,json
import numpy as np
from unittest.mock import patch
import common

def register(stage):
    model=common.ROOT/'results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/gazebo/mirror/model.xml'
    common.register(stage,[Path(__file__),common.HERE/'common.py',common.HERE/'underbody.py',common.HERE/'config.json'],
        [model,*sorted((model.parent/'meshes').glob('*.obj'))],
        'Pre-result geometry-only contracts. Synthetic non-outcome state; no old scientific arrays loaded. Native rendered marker centroid versus independent orthographic pixel projection, fixed anatomical axes, root-transform roundtrip and integration forbidden.')

def test(out,stage):
    import mujoco
    from PIL import ImageDraw
    from underbody import Underbody,project,to_root,root_rotation
    common.verify(common.HERE/stage/'registration.json')
    out.mkdir(parents=True,exist_ok=False)
    config=json.loads((common.HERE/'config.json').read_text())
    model=common.ROOT/'results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/gazebo/mirror/model.xml'
    rows=[]
    def forbidden(*a,**kw):raise RuntimeError('No display integration authorized')
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        u=Underbody(model,config)
        q=np.array([3.,-4.,.4,.9238795325,0,.3826834324,0,-1.,.2,-.1]);q[3:7]/=np.linalg.norm(q[3:7])
        u.draw_robot(q)
        assert not np.any(u.option.geomgroup[3:])
        rows.append({'contract':'original_I114_visual_groups_3_4_5_hidden_floor_removed','pass':True})
        pts=np.array([[.18,0,-.05],[0,.18,.05]])
        colors=([1,0,0,1],[0,0,1,1])
        scene=u.renderer.scene
        for p,c in zip(pts,colors):
            geom=scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.005,.005,.005]),p,np.eye(3).ravel(),np.array(c,dtype=np.float32))
            geom.category=mujoco.mjtCatBit.mjCAT_DECOR;scene.ngeom+=1
        pixels=u.renderer.render();native=project(scene,pts,u.width,u.height)[0]
        for j,c in enumerate(('red','blue')):
            p=pixels.astype(int)
            mask=(p[:,:,0]>150)&(p[:,:,1]<80)&(p[:,:,2]<80) if j==0 else (p[:,:,2]>150)&(p[:,:,0]<80)&(p[:,:,1]<80)
            yy,xx=np.nonzero(mask);assert len(xx)>5
            observed=np.array([xx.mean()+.5,yy.mean()+.5]);error=np.linalg.norm(observed-native[j])
            assert error<1.3,(c,observed,native[j],error)
            rows.append({'contract':'native_raster_projection_'+c,'centroid_pixel':observed.tolist(),'predicted_pixel':native[j].tolist(),'error_px':float(error),'pass':True})
        assert native[0,0]>u.width/2 and native[1,1]>u.height/2
        rows.append({'contract':'underbody_+X_right_+Y_down_+Z_into_screen','pass':True})
        world=pts@root_rotation(q).T+q[:3]
        assert np.max(abs(to_root(world,q)-pts))<1e-12
        rows.append({'contract':'world_current_root_roundtrip','max_abs_m':float(np.max(abs(to_root(world,q)-pts))),'pass':True})
        assert np.array_equal(u.data.qpos[7:],q[7:]) and np.array_equal(u.data.qpos[:7],[0,0,0,1,0,0,0])
        rows.append({'contract':'saved_internal_joints_retained_only_root_normalized','pass':True})
        from PIL import Image
        im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
        for xy in native:d.ellipse((xy[0]-9,xy[1]-9,xy[0]+9,xy[1]+9),outline='white',width=1)
        im.save(out/'geometry_projection_smoke.png')
        rows.append({'contract':'no_physics_integration','pass':True})
        u.close()
    common.write_json(out/'report.json',{'utc':common.utc(),'geometry_only':True,'outcome_data_read':False,'count':len(rows),'contracts':rows,'pass':all(r['pass'] for r in rows)})
    print(json.dumps({'pass':True,'count':len(rows),'out':str(out)}))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['register','test']);p.add_argument('--stage',default='geometry_registered_stage02');p.add_argument('--out',type=Path,default=common.HERE/'geometry_contracts_stage02');a=p.parse_args()
    register(a.stage) if a.mode=='register' else test(a.out,a.stage)
