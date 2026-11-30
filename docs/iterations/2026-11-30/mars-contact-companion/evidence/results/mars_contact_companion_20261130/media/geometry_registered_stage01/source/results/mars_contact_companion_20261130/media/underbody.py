"""Robot-only display with no integration; rigid current-root view and X-ray glyphs."""
import sys
sys.dont_write_bytecode=True
import os
os.environ.setdefault('MUJOCO_GL','egl')
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import mujoco

GREEN=(79,245,139);MAGENTA=(255,91,220);GOLD=(255,206,67);WHITE=(230,238,244);DARK=(8,17,25)
PATCHES=('shell A','shell B','belt A','belt B')
SHORT=('SA','SB','BA','BB')

def font(size):
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',size)

def root_rotation(qpos):
    r=np.zeros(9);mujoco.mju_quat2Mat(r,np.asarray(qpos[3:7],dtype=float))
    return r.reshape(3,3)

def to_root(points,qpos):
    points=np.asarray(points,dtype=float)
    return (points-np.asarray(qpos[:3]))@root_rotation(qpos)

def project(scene,points,width,height):
    """Project into the MONO render using averaged stereo camera and native frustum."""
    cams=scene.camera
    pos=(np.asarray(cams[0].pos,float)+np.asarray(cams[1].pos,float))*.5
    forward=(np.asarray(cams[0].forward,float)+np.asarray(cams[1].forward,float))*.5
    up=(np.asarray(cams[0].up,float)+np.asarray(cams[1].up,float))*.5
    forward/=np.linalg.norm(forward);up/=np.linalg.norm(up)
    right=np.cross(forward,up);right/=np.linalg.norm(right)
    rel=np.atleast_2d(points)-pos
    xyz=np.c_[rel@right,rel@up,rel@forward]
    g=cams[0]
    xy=xyz[:,:2].copy()
    if not g.orthographic:xy*=float(g.frustum_near)/xyz[:,2,None]
    cx=float(g.frustum_center);cy=(float(g.frustum_top)+float(g.frustum_bottom))*.5
    halfheight=(float(g.frustum_top)-float(g.frustum_bottom))*.5
    halfwidth=halfheight*width/height
    px=(xy[:,0]-cx)/halfwidth*.5*width+width*.5
    py=height*.5-(xy[:,1]-cy)/halfheight*.5*height
    return np.c_[px,py],xyz[:,2]>0

class Underbody:
    def __init__(self,model_path,config,width=600,height=500):
        self.model=mujoco.MjModel.from_xml_path(str(model_path))
        self.data=mujoco.MjData(self.model)
        self.width,self.height=width,height
        self.config=config
        floor=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
        if floor>=0:self.model.geom_group[floor]=4
        # Reposition display illumination below the robot, leaving robot geometry intact.
        for i in range(self.model.nlight):
            self.model.light_pos[i]=[(-1 if i else 1)*.5,-.4,-1.]
            self.model.light_dir[i]=[0,0,1]
            self.model.light_castshadow[i]=False
        self.model.vis.headlight.ambient[:]=[.5,.5,.5]
        self.model.vis.headlight.diffuse[:]=[.65,.65,.65]
        self.model.vis.headlight.specular[:]=[.1,.1,.1]
        self.camera=mujoco.MjvCamera();self.camera.type=mujoco.mjtCamera.mjCAMERA_FREE
        cam=config['camera'];self.camera.azimuth=cam['azimuth_deg'];self.camera.elevation=cam['elevation_deg']
        self.camera.distance=cam['distance_m'];self.camera.orthographic=int(cam['orthographic'])
        self.camera.lookat[:]=cam['lookat_root_m']
        self.option=mujoco.MjvOption();self.option.geomgroup[4]=False;self.option.geomgroup[5]=False
        self.renderer=mujoco.Renderer(self.model,height=height,width=width,max_geom=1500)

    def draw_robot(self,qpos):
        q=np.array(qpos,dtype=float,copy=True)
        q[:3]=0.;q[3:7]=[1,0,0,0]
        self.data.qpos[:]=q;self.data.qvel[:]=0.
        mujoco.mj_forward(self.model,self.data)
        self.renderer.update_scene(self.data,camera=self.camera,scene_option=self.option)
        self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=False
        return Image.fromarray(self.renderer.render())

    def display(self,payload,k):
        q=payload['qpos'][k]
        image=self.draw_robot(q);draw=ImageDraw.Draw(image)
        scene=self.renderer.scene
        # Anatomical frame is fixed, not inferred travel heading.
        coords,valid=project(scene,np.array([[0,0,0],[.09,0,0],[0,.09,0]]),self.width,self.height)
        origin=tuple(coords[0])
        for n,color in ((1,(235,120,110)),(2,(140,190,255))):
            end=tuple(coords[n]);draw.line([origin,end],fill=color,width=2)
            draw.ellipse((end[0]-3,end[1]-3,end[0]+3,end[1]+3),fill=color)
            draw.text((end[0]+5,end[1]+3),'+X' if n==1 else '+Y',font=font(17),fill=color,stroke_width=1,stroke_fill=DARK)
        draw.text((12,10),'UNDERSIDE · current platform frame',font=font(19),fill=WHITE)
        draw.text((12,36),'Looking up +Z · terrain hidden · X-ray markers',font=font(16),fill=(190,207,221))
        # Small loaded patch means show multi-support; equivalent mean gets the main ring.
        def positions(name):return project(scene,to_root(payload[name][k],q),self.width,self.height)[0]
        truth_patch=positions('truth_patch_point_world')
        truthmask=np.asarray(payload['truth_patch_valid'][k],bool)
        for j in np.flatnonzero(truthmask):
            p=truth_patch[j];self.glyph(draw,p,'circle',GREEN,7,2)
            draw.text((p[0]+9,p[1]+7),SHORT[j],font=font(14),fill=GREEN,stroke_width=1,stroke_fill=DARK)
        # Candidate markers are per-patch future support REGIONS pulled back to current patch pose.
        preview=positions('preview_mapped_current_world')
        exposed=np.asarray(payload['preview_exposed'][k],bool)&np.asarray(payload['preview_valid'][k],bool)
        weights=payload['preview_saved_prep_weight'][k]
        for j in np.flatnonzero(exposed):
            p=preview[j];self.glyph(draw,p,'diamond',GOLD,18 if weights[j]>0 else 14,4 if weights[j]>0 else 2)
            draw.text((p[0]+19,p[1]-20),SHORT[j],font=font(14),fill=GOLD,stroke_width=1,stroke_fill=DARK)
        if bool(payload['truth_equivalent_valid'][k]):self.glyph(draw,positions('truth_equivalent_world')[0],'circle',GREEN,12,4)
        if bool(payload['observer_equivalent_valid'][k]):self.glyph(draw,positions('observer_equivalent_world')[0],'cross',MAGENTA,11,4)
        return image

    @staticmethod
    def glyph(draw,p,kind,color,r,width):
        if not np.all(np.isfinite(p)):return
        x,y=map(float,p)
        # Thin dark halo prevents highlights from disappearing on the underlying shell.
        if kind=='circle':
            box=(x-r,y-r,x+r,y+r);draw.ellipse(box,outline=DARK,width=width+3);draw.ellipse(box,outline=color,width=width)
        elif kind=='diamond':
            points=[(x,y-r),(x+r,y),(x,y+r),(x-r,y),(x,y-r)]
            draw.line(points,fill=DARK,width=width+3,joint='curve');draw.line(points,fill=color,width=width,joint='curve')
        elif kind=='cross':
            for line in [[(x-r,y-r),(x+r,y+r)],[(x-r,y+r),(x+r,y-r)]]:
                draw.line(line,fill=DARK,width=width+3);draw.line(line,fill=color,width=width)

    def close(self):self.renderer.close()
