"""Synthetic display boundary contracts; never reads physical recordings."""
from pathlib import Path
import importlib.util,json
from types import SimpleNamespace
import numpy as np
from PIL import ImageFont
HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('i105_display_contract',HERE/'render_v2.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
def family(label,held=False,stop=133.):
 q=np.zeros((1,9));q[:,3]=1
 f={} if label=='N' else dict(control_base_reference_quat=[1,0,0,0],control_normal=[0,0,1],mode='idle',delivered_offset_rad=[0,0,0],used_support_command=[0]*5,raw_native_support_command=[0]*5)
 if label=='J':f['goal_release']=dict(mode='native_goal',effective_time_constant_s=0.,release_fraction=1.)
 log=dict(time_s=np.array([stop]),qpos=q,qvel=np.zeros((1,8)),reference_xy=np.zeros((1,2)),reference_quat=np.array([[1,0,0,0]]),desired_velocity=np.zeros((1,2)),true_load=np.ones((1,4)),inferred_load=np.ones((1,4)),previous_input=np.zeros((1,5)),normal=np.array([[0,0,1]]),held=np.array([held]),raw_vref=np.zeros((1,9)),used_vref=np.zeros((1,9)),error=np.zeros((1,18)))
 return dict(log=log,features={0:dict(feature=f,raw_native_reference_quat=[1,0,0,0])},signals={k:np.zeros(1) for k in ['native_up_error_deg','tilt_deg','total_angular_deg_s','world_z_deg_s']},comparison_label='H',comparison_error=np.zeros(1),goal_xy=np.zeros(2),path_error=np.zeros(1),outcome=dict(physical_failure='synthetic earlystop' if stop<133 else None))
def main():
 out=HERE/'contracts_stage02';out.mkdir(exist_ok=False);times=m.moments('goal');assert len(times)==261 and times[0]==120 and times[-1]==133;assert np.all(np.rint(np.diff(times)/.005)==10)
 viewer=SimpleNamespace(_draw=lambda *a:np.zeros((500,800,3),np.uint8));fonts=SimpleNamespace(font=lambda size:ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',size))
 a,sched=m.composite(133,{k:family(k) for k in ['H','K','L']},None,None,None,None,viewer,fonts,'goal');assert all(x['terminal_new_command_unheld'] for x in sched);__import__('PIL.Image',fromlist=['Image']).fromarray(a).save(out/'synthetic_full133.png')
 calls=[];viewer._draw=lambda *a:(calls.append(1) or np.zeros((500,800,3),np.uint8));a,sched=m.composite(133,dict(H=family('H'),K=family('K'),L=family('L',stop=125.)),None,None,None,None,viewer,fonts,'goal');assert len(calls)==2 and sched[2]['missing_after_actual_stop'];__import__('PIL.Image',fromlist=['Image']).fromarray(a).save(out/'synthetic_partial133.png')
 full=m.moments('full');assert len(full)==1331 and full[0]==0 and full[-1]==133 and np.all(np.rint(np.diff(full)/.005)==20)
 a,ss=m.composite(133,dict(N=family('N'),L=family('L')),None,None,None,None,viewer,fonts,'full');assert all(x['terminal_new_command_unheld'] for x in ss);__import__('PIL.Image',fromlist=['Image']).fromarray(a).save(out/'synthetic_full_NL133.png')
 calls.clear();a,ss=m.composite(133,dict(N=family('N'),L=family('L',stop=125.)),None,None,None,None,viewer,fonts,'full');assert len(calls)==1 and ss[1]['missing_after_actual_stop'];__import__('PIL.Image',fromlist=['Image']).fromarray(a).save(out/'synthetic_partial_NL133.png')
 (out/'report.json').write_text(json.dumps(dict(synthetic_only=True,new_L_outcome_arrays_read=False,frames=261,exact_source_spacing_s=.05,actual_per_panel_unheld=True,early_stop_black_no_pose=True,source=m.sources()),indent=2)+'\n');print('5 display contracts passed: goal grid/terminal/earlystop plus full grid/terminal/earlystop')
if __name__=='__main__':main()
