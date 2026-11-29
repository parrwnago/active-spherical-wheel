"""I99 registered whole-route and gap comparisons from recorded poses only."""
from pathlib import Path
from datetime import datetime,timezone
from unittest.mock import patch
import argparse,hashlib,importlib.util,json,os,shutil,sys,textwrap
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
I94=ROOT/'results/gap_hold_probe_20261128/publication/render.py';FPS=20;PANEL=800;HEIGHT=1080;RENDER_HEIGHT=500
SCENES={'full':dict(panels=['N','R','M'],window=[0.,45.],speed=2.),'event':dict(panels=['N','R','M'],window=[20.,33.],speed=1.)}
REG=HERE/'registered_source_stage03/registration.json';CASE='straight_m100_N'
def module(p,name):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);sys.modules[name]=m;s.loader.exec_module(m);return m
old=module(I94,'i102_old_display');binding,save,source_index=old.binding,old.save,old.source_index

def moments(kind):
 c=SCENES[kind];lo,hi=c['window'];return lo+np.arange(round((hi-lo)*FPS/c['speed'])+1)*c['speed']/FPS

def sources():
 files=[Path(__file__).resolve(),I94,*old.dependencies(),ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py',ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py']
 return {str(p.relative_to(ROOT)):binding(p) for p in files}
def register():
 REG.parent.mkdir(exist_ok=False);save(REG,dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),source=sources(),scenes=SCENES,frames={k:len(moments(k)) for k in SCENES},outcome_arrays_previously_read=True,
  earlier_selection={str(p.relative_to(HERE)):binding(p) for p in [HERE/'selection_stage01/selection.json']},
  timing='Caption-only correction after encoded QA: wrong +0.9rad header becomes actual -1.0rad. Outcome arrays already read. All earlier cuts/grids/calculations unchanged. Initial source, interrupted fullattempt, exactretry and incorrect-caption videos retained. Stage02registration had stale before-read wording and was not used to render; this registration corrects chronology.',
  source_grid='Exact100ms full/50ms gap sourceposes; no interpolation/timealignment.',
  stop='BlackNO RECORDED DATA panels after each actualarmstop; never fabricate/holdpoststopposes. Nativecommand_held_after_row drives eachpanelcaption; All complete N/R/M45 terminalUNHELD; event33 held unless an arm actually stops.',
  scope='FullN/R/M45 andfixed20–33; latejerk/actualgoalhold visible; noadoptionclaim. RawGazebo/DARTposes displayed viaMuJoCo with integrationforbidden.'))
 shutil.copy2(Path(__file__),REG.parent/'render.py');print(json.dumps(dict(path=str(REG),**binding(REG))))
def paths(outer):
 inner=outer/'child/campaign/runs'/CASE
 return dict(outer=outer,precision=inner/'precision.npz',rollout=inner/'rollout.npz',provenance=inner/'provenance.json',config=inner/'source_snapshot/config/model.yaml',outcome=outer/'outcome.json',features=outer/'feature_rows.jsonl',manifest=outer/'artifact_manifest.json')
def prepare(a):
 assert json.loads(REG.read_text())['source']==sources();cfg=SCENES[a.kind];allpaths={'N':a.native,'R':a.reference,'M':a.candidate};ps={k:paths(allpaths[k].resolve()) for k in cfg['panels']};bound={str(REG.relative_to(ROOT)):binding(REG)};models={};protocol=None
 for label,p in ps.items():
  o=json.loads(p['outcome'].read_text());manifest=json.loads(p['manifest'].read_text())['files'];assert o['iteration']=='I-102' and o['integrity_passed'];assert o['job']['variant']==label
  expected=45.;assert 0<o['actual_end_s']<=expected+1e-8
  if label=='N':assert o['physical_horizon_reached'] and o['native_all79_exact']
  if label=='R':assert o['physical_horizon_reached'] and o['historical_R_all79_exact']
  if protocol is None:protocol=o['protocol_sha256']
  assert o['protocol_sha256']==protocol
  for key in ['precision','rollout','provenance','config','outcome','features']:
   f=p[key];assert binding(f)==manifest[str(f.relative_to(p['outer']))];bound[str(f.relative_to(ROOT))]=binding(f)
  bound[str(p['manifest'].relative_to(ROOT))]=binding(p['manifest']);prov=json.loads(p['provenance'].read_text());models[label]={}
  for key in ['mirror_xml','physical_sdf']:
   f=Path(prov['models'][key]).resolve();assert f.is_relative_to(p['outer']) and binding(f)==manifest[str(f.relative_to(p['outer']))];models[label][key]=str(f);bound[str(f.relative_to(ROOT))]=binding(f)
 yard=ROOT/'assets/gazebo/third_party/leo_simulator-ros2/leo_gz_worlds/models/marsyard2021_terrain'
 for f in [yard/'dem/marsyard_terrain_hm.tif',*[yard/'meshes'/f'{name}.obj' for name in ['lava','rocks_big','rocks_medium']]]:bound[str(f.relative_to(ROOT))]=binding(f)
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);save(out/'registered_before_arrays.json',dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),source=sources(),inputs=bound,models=models,kind=a.kind,settings=cfg,frames=len(moments(a.kind))))
 return out,ps,models,bound

def up(q):
 q=np.asarray(q,float);w,x,y,z=q/np.linalg.norm(q);return np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])
def angle(a,b):return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b)),a@b)))
def load(p,kind,orientation,metrics):
 fields=dict(time_s='time_s',qpos='exact_qpos',qvel='exact_qvel',reference_xy='exact_reference_xy',reference_quat='exact_reference_quat',desired_velocity='exact_reference_velocity_m_s',true_load='truth_patch_loads_N',inferred_load='exact_estimated_support_loads_N',previous_input='exact_previous_applied',normal='exact_estimated_normal',held='command_held_after_row',bounds='exact_input_bounds',allocation='exact_allocation_drive_reference',feedback_vref='exact_feedback_reference_qvel',equilibrium='exact_equilibrium_command',ff='exact_rolling_feedforward',support='exact_support_command',lqr='exact_lqr_command')
 with np.load(p['precision'],allow_pickle=False) as z:log={k:z[v].copy() for k,v in fields.items()}
 with np.load(p['rollout'],allow_pickle=False) as z:
  log['ground_height_m']=z['ground_height_m'].astype(float)
  for key in ['time_s','qpos','qvel','reference_xy']:assert np.array_equal(z[key],log[key].astype(z[key].dtype))
 o=json.loads(p['outcome'].read_text());assert len(log['time_s'])==o['precision_rows'] and abs(log['time_s'][-1]-o['actual_end_s'])<1e-8
 needed={source_index(log['time_s'],float(t)) for t in moments(kind) if t<=log['time_s'][-1]+1e-8};features={};count=0
 with p['features'].open() as stream:
  for i,line in enumerate(stream):
   count=i+1
   if i in needed:features[i]=json.loads(line);assert abs(features[i]['time_s']-log['time_s'][i])<1e-8
 assert count==len(log['time_s']) and set(features)==needed
 signals=orientation(log['qpos'],log['qvel'],log['reference_quat']);path=metrics.legacy.geometric_polyline('straight',4097)
 return dict(log=log,features=features,signals=signals,outcome=o,path_error=metrics.legacy.polyline_distance(log['qpos'][:,:2],path))

def composite(moment,runs,plant,renderer,camera,option,viewer,trusted,kind):
 from PIL import Image,ImageDraw
 cfg=SCENES[kind];frame=Image.new('RGB',(PANEL*len(runs),HEIGHT),(13,21,31));d=ImageDraw.Draw(frame)
 phase='STARTUP' if moment<3 else 'GOAL HOLD' if moment>=35 else 'MOTION'
 d.text((20,10),f'I-102 | straight | shaft -1.0 rad | shared physical t={moment:06.2f}s | {cfg["speed"]:g}x | {phase}',font=trusted.font(25),fill='white')
 d.text((20,47),'Recorded Gazebo/DART | yaw 113 deg, then free | Original 45 s route, goal hold 35–45 s | EXPERIMENTAL',font=trusted.font(18),fill=(190,205,220));schedule=[]
 labels={'N':'Native baseline (N)','R':'Original reference limiter (R)','M':'Minimum-violation fallback (M)'}
 for col,(label,r) in enumerate(runs.items()):
  left=col*PANEL;log=r['log'];stop=float(log['time_s'][-1]);terminal=False
  if moment>stop+1e-8:
   d.rectangle((left,84,left+PANEL-1,963),fill=(24,26,31));d.text((left+13,90),labels[label],font=trusted.font(23),fill='white')
   lines=['NO RECORDED STATE AFTER STOP',f'Last recorded physical time: {stop:.3f}s',f'Physical failure: {r["outcome"]["physical_failure"]}', 'Last emitted command is UNHELD.', 'No held pose or fabricated recovery is displayed.']
   for j,line in enumerate(lines):
    for k,part in enumerate(textwrap.wrap(line,65)):d.text((left+20,260+j*100+k*28),part,font=trusted.font(20),fill=(230,190,120))
   schedule.append(dict(panel=label,physical_time_s=moment,missing_after_actual_stop=True,actual_stop_s=stop));continue
  i=source_index(log['time_s'],moment);row=r['features'][i];f=row['feature'];sig=r['signals'];cap=log['bounds'][i]
  native=(log['equilibrium'][i]+log['ff'][i]+log['support'][i]+log['lqr'][i]) if label=='N' else np.asarray(f['native_presync_command'])
  projected=native if label=='N' else np.asarray(f['projected_presync_command'])
  alpha=1. if label=='N' else f['scale'];interval='n/a' if label=='N' else str(f['feasible_scalar_exists']);within=bool(np.all(abs(projected)<=cap+1e-12))
  status='native / no limiter' if label=='N' else {'native':'native','reference_limited':'reference limited','no_feasible_scalar_native_fallback':'infeasible / native fallback','minimum_violation_infeasible_fallback':'infeasible / minimum violation'}[f['status']]
  rawref=log['allocation'][i,:3];usedref=log['feedback_vref'][i,6:9]
  frame.paste(Image.fromarray(viewer._draw(plant,renderer,log,i,camera,option,True)),(left,84));d=ImageDraw.Draw(frame);d.rectangle((left,84,left+PANEL-1,119),fill=(15,24,34));d.text((left+13,87),labels[label],font=trusted.font(22),fill='white')
  fmt=lambda v:', '.join(f'{x:+.3f}' for x in v)
  lines=[f'Timed / path / goal error: {1000*np.linalg.norm(log["qpos"][i,:2]-log["reference_xy"][i]):.1f} / {1000*r["path_error"][i]:.1f} / {1000*np.linalg.norm(log["qpos"][i,:2]-log["planned_xy"][-1]):.1f} mm',
   f'XY speed / desired: {1000*np.linalg.norm(log["qvel"][i,:2]):.2f} / {1000*np.linalg.norm(log["desired_velocity"][i]):.2f} mm/s',
   'Physical shell A/B, belt A/B pressure: '+', '.join(f'{x:.2f}' for x in log['true_load'][i])+' N',
   'Inferred shell A/B, belt A/B: '+', '.join(f'{x:.2f}' for x in log['inferred_load'][i])+' N',
   f'Scale alpha: {alpha:.5f} | {status}',
   f'Feasible interval / projected within box: {interval} / {within}',
   f'Normalized request native / projected: {np.max(abs(native/cap)):.4f} / {np.max(abs(projected/cap)):.4f}',
   'Joint refs raw / used: '+fmt(rawref)+' / '+fmt(usedref)+' rad/s',
   f'Body tilt / own up error: {sig["tilt_deg"][i]:.2f} / {sig["native_up_error_deg"][i]:.2f} deg',
   f'Up error to saved N target: {r["saved_N_error"][i]:.2f} deg',
   f'Total platform angular speed: {sig["total_angular_deg_s"][i]:.2f} deg/s',
   'Preceding motor torques: '+fmt(log['previous_input'][i,:3])+' Nm',
   'Preceding belt speeds: '+fmt(log['previous_input'][i,3:])+' m/s']
  for j,line in enumerate(lines):d.text((left+13,590+j*25),line,font=trusted.font(15),fill=(230,235,241))
  terminal=not bool(log['held'][i]);d.text((left+13,930),'Terminal new command UNHELD; no later physics.' if terminal else 'New command acts after this state; following hold recorded.',font=trusted.font(16),fill=(224,183,110));schedule.append(dict(panel=label,source_row=i,physical_time_s=moment,recorded_pose_time_s=float(log['time_s'][i]),terminal_new_command_unheld=terminal,actual_stop_s=stop,missing_after_actual_stop=False))
  if col:d.line((left,84,left,964),fill=(81,94,105),width=2)
 d.text((20,980),'Orange: shared planned path/current target | Cyan: recorded wheel centre | Fixed shared world-up camera',font=trusted.font(20),fill=(236,190,114))
 d.text((20,1017),'Pressure: last solve, not 5 ms average. Original R feasible logic and actual reference/cache scope; M changes only infeasible fallback.',font=trusted.font(17),fill=(186,199,211))
 d.text((20,1050),'MuJoCo display only, no dynamics. Caps [1.5,.6,.6] Nm, belts .60 m/s. Missing post-stop data explicit; no acceptance/default claim.',font=trusted.font(17),fill=(166,180,193))
 return np.asarray(frame),schedule

def decode(video,out,kind,selected,width):
 import imageio_ffmpeg
 from PIL import Image
 original=binding(video);stream=imageio_ffmpeg.read_frames(str(video),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(stream);saved=[];count=0
 assert meta['size']==(width,HEIGHT) and meta['fps']==FPS
 for i,data in enumerate(stream):
  count=i+1
  if i in selected:
   name=f'decoded_{i:04d}_{moments(kind)[i]:06.2f}s.jpg';Image.frombytes('RGB',meta['size'],data).save(out/name,quality=95);saved.append(name)
 assert count==len(moments(kind)) and binding(video)==original and abs(meta['duration']-count/FPS)<.03
 return dict(**original,frames=count,duration_s=meta['duration'],all_frames_decoded=True,saved_frames=saved)
def run(a):
 out,ps,models,bound=prepare(a);cfg=SCENES[a.kind];orientation=module(old.I91,'i102_orientation').orientation;trusted=module(old.TRUSTED,'i102_fonts');geometry=module(old.GEOMETRY,'i102_geometry');route=module(old.ROUTE,'i102_route');metrics=module(ROOT/'results/baseline_trajectory_suite_20261128/evaluation/core.py','i102_display_distance')
 runs={k:load(p,a.kind,orientation,metrics) for k,p in ps.items()};native=runs['N']['log'];planned=route.samples('straight')['xy_m'][::4]
 for r in runs.values():
  log=r['log'];assert np.array_equal(log['time_s'],native['time_s'][:len(log['time_s'])]);log['planned_xy']=planned;r['saved_N_error']=orientation(log['qpos'],log['qvel'],native['reference_quat'][:len(log['time_s'])])['native_up_error_deg']
 extent=np.concatenate([planned,*[r['log'][key][:,:2] for r in runs.values() for key in ['qpos','reference_xy']]]);low,high=extent.min(axis=0),extent.max(axis=0);centre=(low+high)/2;span=max(.5,float(np.max(high-low)));bounds=tuple(float(x) for x in [low[0]-.8,high[0]+.8,low[1]-.8,high[1]+.8])
 from spherical_wheel.gazebo.mars import MarsYard
 from spherical_wheel.gazebo.mars_compare import replay_plant
 from spherical_wheel import offroad_view as viewer
 import mujoco,yaml,imageio.v2 as imageio
 assert len({binding(p['config'])['sha256'] for p in ps.values()})==1
 config=yaml.safe_load(ps['N']['config'].read_text());yard=MarsYard();cam=dict(lookat=[float(centre[0]),float(centre[1]),float(yard.height(*centre)+.1)],azimuth=23.,elevation=-32.,distance=max(1.45,1.9*span));camera=viewer._camera(cam['lookat'],23.,-32.,cam['distance'])
 def forbidden(*x,**y):raise AssertionError('No display dynamics integration')
 video=out/f'straight_{"_".join(cfg["panels"])}_{a.kind}_{cfg["speed"]:g}x.mp4';n=len(moments(a.kind));selected={0,n-1}
 for t in ([20.6,21.,32.1,35.4,45.] if a.kind=='full' else [20.6,21.,32.1,33.]):selected.add(int(round((t-cfg['window'][0])*FPS/cfg['speed'])))
 schedule=[]
 with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
  plant=replay_plant(config,yard,bounds,out/'scene');checks=geometry.robot_geometry_checks(models,plant.model,mujoco);option=mujoco.MjvOption();option.geomgroup[3:]=0
  with mujoco.Renderer(plant.model,height=RENDER_HEIGHT,width=PANEL) as renderer:
   with imageio.get_writer(video,fps=FPS,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2']) as writer:
    for i,moment in enumerate(moments(a.kind)):
     frame,panels=composite(float(moment),runs,plant,renderer,camera,option,viewer,trusted,a.kind);writer.append_data(frame);schedule.append(dict(frame=i,physical_time_s=float(moment),panels=panels))
     if i%100==0:print(json.dumps(dict(frame=i,time_s=float(moment))),flush=True)
 decoded=decode(video,out,a.kind,selected,len(runs)*PANEL)
 for name,expected in bound.items():assert binding(ROOT/name)==expected,name
 assert json.loads(REG.read_text())['source']==sources();save(out/'display_schedule.json',schedule);save(out/'metadata.json',dict(iteration='I-102',kind=a.kind,video=decoded,geometry_checks=checks,camera=cam,settings=cfg,arm_stop_times_s={k:float(r['log']['time_s'][-1]) for k,r in runs.items()},boundary='Recordedpose-only display; per-armheldflag/missingpoststop handling; noacceptanceclaim.'))
 save(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):binding(p) for p in out.rglob('*') if p.is_file() and 'scene' not in p.relative_to(out).parts}));print(json.dumps(dict(output=str(out),video=decoded)))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register-only',action='store_true');ap.add_argument('--kind',choices=SCENES);ap.add_argument('--native',type=Path);ap.add_argument('--reference',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args()
 if a.register_only:register()
 else:run(a)
