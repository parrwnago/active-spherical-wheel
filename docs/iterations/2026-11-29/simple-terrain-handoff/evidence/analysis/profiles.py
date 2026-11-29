"""Later static reading figure from the prospectively registered I109 profile plan.
No episode/outcome/trajectory data or controller queries are read.
"""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,importlib.util,json,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];OUT=BASE/'analysis/profiles_stage01'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2);f.write('\n')
def main():
 OUT.mkdir(exist_ok=False);source=BASE/'fixture/terrain_route.py';s=importlib.util.spec_from_file_location('i109_profile_fixed_fixture',source);fixture=importlib.util.module_from_spec(s);sys.modules[s.name]=fixture;s.loader.exec_module(fixture);plan=BASE/'publication/profile_plan.json';meta={name:json.loads((BASE/f'fixture/validation_stage01/worlds/{name}/world_info.json').read_text()) for name in ['flat','ramp','bank']};inputs=[source,BASE/'fixture/settings.json',plan,BASE/'fixture/validation_stage01/report.json',*[Path(x['mesh']) for x in meta.values()]];write(OUT/'registered_before_static_data.json',dict(utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Staticprofilefigureonly, prospectiveplan; noepisodeoutcomesorcontrol. Analyticcurvesandvalidatedphysicalmeshverticeslabelledseparately.'))
 x=np.linspace(-.3,1.5,901);ys=[-.15,0.,.15];colors=['#377eb8','#222222','#e67e22'];fig,axs=plt.subplots(3,3,figsize=(13,10),sharex=True);summary={}
 for col,name in enumerate(['flat','ramp','bank']):
  terrain=fixture.make_terrain(name);vertices,faces,_=fixture.read_obj_mesh(meta[name]['mesh']);summary[name]=dict(mesh=bind(Path(meta[name]['mesh'])),height_at_start_m=terrain.height(0,0),height_at_goal_m=terrain.height(1.2,0))
  for y,color in zip(ys,colors):
   values=np.array([terrain.evaluate(float(xx),y) for xx in x]);label=f'y={y:+.2f} m';axs[0,col].plot(x,1000*values[:,0],color=color,label=label);axs[1,col].plot(x,np.degrees(np.arctan(values[:,1])),color=color);axs[2,col].plot(x,np.degrees(np.arctan(values[:,2])),color=color);choose=(abs(vertices[:,1]-y)<1e-7)&(vertices[:,0]>=-.3-1e-8)&(vertices[:,0]<=1.5+1e-8);vv=vertices[choose];vv=vv[np.argsort(vv[:,0])][::5];axs[0,col].scatter(vv[:,0],1000*vv[:,2],s=10,color=color,marker='x',alpha=.55)
  axs[0,col].set_title(name.capitalize(),size=14,weight='bold');axs[0,col].legend(fontsize=8)
  for ax in axs[:,col]:
   for j,mark in enumerate([.25,.45,.75,.95]):ax.axvline(mark,color='grey',ls=':',lw=.8);ax.text(mark,1.01,'abcd'[j],transform=ax.get_xaxis_transform(),ha='center',size=8)
   ax.grid(alpha=.2);ax.set_xlim(-.3,1.5)
  axs[2,col].set_xlabel('World x along the path (m)')
 for ax,label in zip(axs[:,0],['Surface height (mm)','Longitudinal grade (deg)','Transverse grade (deg)']):ax.set_ylabel(label)
 fig.suptitle('I109 simple maps: exact flat approaches, controlled slope transitions, flat exits',size=15,weight='bold');fig.text(.04,.055,'Solid: analytic terrain used by kinematic mirror. Crosses: vertices of the validated 10 mm physical triangle mesh.\nSections show the designed path corridor y=0 and ±0.15 m; colored bars in videos identify a/b/c/d.\nBank: centerline height stays zero; cross grade reaches 6°, while off-center twist can make resultant slope larger.\nNo terrain holes or rocks; the robot’s existing hemisphere seam remains. Terrain truth is used only for setup/evaluation/display.',size=9);fig.tight_layout(rect=(.02,.14,.99,.95));fig.savefig(OUT/'terrain_profiles.png',dpi=150);fig.savefig(OUT/'terrain_profiles.pdf');plt.close(fig);write(OUT/'report.json',dict(plan=bind(plan),maps=summary,scope='Same3fixtures, staticprofileonly; physicalfacet/analyticnormalerrorsareinfixturevalidationreport.'));write(OUT/'artifact_manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(str(OUT/'terrain_profiles.png'))
if __name__=='__main__':main()
