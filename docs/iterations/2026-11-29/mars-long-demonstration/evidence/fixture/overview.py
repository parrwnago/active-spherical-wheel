"""I114 source-bound static Mars overview; no physics or case outcomes."""
from pathlib import Path
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'overview_registered_stage01';OUT=HERE/'overview_stage01'
def bind(p):
 p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def register():
 from spherical_wheel.gazebo.mars import YARD
 sources=[Path(__file__),ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py',ROOT/'src/spherical_wheel/model.py']
 inputs=[*sorted(p for p in YARD.rglob('*') if p.is_file()),ROOT/'generated/model_config.json']
 REG.mkdir(parents=True,exist_ok=False)
 for p in sources:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in sources},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Static elevation/slope/nativefeatures overview BEFORE geometry inspection or final route selection. Geometry-only exploration is allowed; no controller or case outcomes, physics, easy-case search or route acceptance claim. Final selectedroute gets separate freeze and validation before physical GO.'))
def run():
 reg=json.loads((REG/'registration.json').read_text())
 for n,v in {**reg['sources'],**reg['inputs']}.items():assert bind(ROOT/n)==v,n
 from spherical_wheel.gazebo.mars import MarsYard,feature_triangles
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 from matplotlib.colors import LightSource
 yard=MarsYard();features=feature_triangles();OUT.mkdir(exist_ok=False)
 h=yard.heights;dy,dx=np.gradient(h,yard.spacing);slope=np.degrees(np.arctan(np.hypot(dx,dy)))
 shade=LightSource(azdeg=315,altdeg=45).shade(h,cmap=plt.get_cmap('terrain'),vert_exag=2,dx=yard.spacing,dy=yard.spacing,blend_mode='soft')
 fig,axs=plt.subplots(1,2,figsize=(16,8));extent=[-yard.size/2,yard.size/2,-yard.size/2,yard.size/2]
 axs[0].imshow(shade,extent=extent,origin='upper');im=axs[1].imshow(slope,extent=extent,origin='upper',vmin=0,vmax=30,cmap='magma');fig.colorbar(im,ax=axs[1],label='DEM finite-difference slope(deg), not exact facet slopes')
 summaries={}
 colors={'lava':'#ff00ff','rocks_big':'#00ffff','rocks_medium':'#00cc33'}
 for name,tri in features.items():
  center=tri.mean(axis=1);sample=center[::max(1,len(center)//15000)]
  for ax in axs:ax.scatter(sample[:,0],sample[:,1],s=1,c=colors[name],alpha=.5,label=name)
  zabove=center[:,2]-yard.heights_at(center[:,0],center[:,1])
  summaries[name]=dict(triangles=len(tri),bounds_xyz_m=[tri.min(axis=(0,1)).tolist(),tri.max(axis=(0,1)).tolist()],centroid_above_dem_m=dict(min=float(zabove.min()),p50=float(np.percentile(zabove,50)),p95=float(np.percentile(zabove,95)),max=float(zabove.max())))
 for ax in axs:
  ax.plot(-2.4,10.,'w*',markersize=10,label='I113 oldsmallsite');ax.set(xlabel='WorldX(m)',ylabel='WorldY(m)',aspect='equal');ax.grid(alpha=.2);ax.legend(fontsize=8,loc='lower left')
 axs[0].set_title('Native MarsYard2021: elevation hillshade and originalfeatures');axs[1].set_title('Terrain overview: inspect before selecting one broadtour')
 fig.tight_layout();fig.savefig(OUT/'mars_map_overview.png',dpi=180);plt.close(fig)
 save(OUT/'report.json',dict(iteration='I-114',scope='Geometry-only exploratory overview; route not selected and no physical/control outcomes.',dem=dict(bounds_xy_m=extent,samples=h.shape,spacing_m=yard.spacing,height_range_m=[float(h.min()),float(h.max())]),features=summaries,no_physics=True,no_case_outcomes=True))
 for n,v in {**reg['sources'],**reg['inputs']}.items():assert bind(ROOT/n)==v,n
 save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()})
 print(json.dumps(json.loads((OUT/'report.json').read_text()),indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','run']);a=p.parse_args();register() if a.action=='register' else run()
