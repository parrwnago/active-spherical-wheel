"""Later I109 evidence/media QA receipt; no controller or dynamics execution."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
from PIL import Image
import numpy as np
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];OUT=BASE/'publication/qa_stage01'
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 OUT.mkdir(exist_ok=False)
 media={};reviewed=[]
 for terrain,first_frame in [('flat',150),('ramp',100),('bank',100)]:
  stage=BASE/f'publication/{terrain}_full_stage02';meta=json.loads((stage/'metadata.json').read_text());schedule=json.loads((stage/'display_schedule.json').read_text());assert len(schedule)==326 and meta['video']['frames']==326 and meta['video']['all_frames_decoded'];assert meta['mesh_top_parity']['top_faces_exact'] and meta['mesh_top_parity']['physical_top_faces']==67200;assert all(row['passed'] for row in meta['robot_geometry'].values());assert all(row['robot_bodies']==4 and row['robot_geoms']==111 for row in meta['robot_geometry'].values())
  for i,row in enumerate(schedule):
   assert abs(row['physical_time_s']-i*.1)<1e-8
   for panel in row['panels']:
    assert not panel['censored'];assert panel['source_row']==round(i*.1/.005);assert abs(panel['physical_time_s']-panel['recorded_pose_time_s'])<1e-8;assert panel['terminal_new_command_unheld']==(i==325)
  closure=BASE/f'analysis/units_binding_{terrain}_stage02/closure.json';assert json.loads(closure.read_text())['frozen_renderer_unchanged'];media[terrain]=dict(video=meta['video'],geometry=meta['robot_geometry'],mesh_parity=meta['mesh_top_parity'],schedule_verified=True,actual_display_wrapper_closure=bind(closure))
  for frame in [first_frame,325]:
   image=stage/f'decoded_{frame:04d}_{frame*.1:06.2f}s.jpg';assert image.exists();reviewed.append(image)
 reading=BASE/'analysis/findings_stage02';figures=[reading/f'page_{i}.png' for i in range(1,5)]
 for p in figures:
  a=np.asarray(Image.open(p).convert('RGB'));ink=np.any(a<200,axis=2);ys=np.flatnonzero(ink.any(axis=1));assert ys[0]>0 and ys[-1]<a.shape[0]-1
 for area in ['evaluation','verification','publication']:
  reg=json.loads((BASE/f'{area}/registered_stage01/registration.json').read_text());source=reg.get('sources',{})
  for name,expected in source.items():assert bind(ROOT/name)==expected,name
 comparison=json.loads((BASE/'verification/comparison_stage01/report.json').read_text());assert comparison['all_agree'];primary=json.loads((BASE/'evaluation/completed_stage01/report.json').read_text());assert len(primary['cases'])==6 and all(primary['cases'][name]['performance_passed'] for name in ['flat_N','ramp_N','bank_N']);assert not primary['cases']['ramp_S0']['performance_passed']
 report=dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),result='PASS',new_physics_in_QA=False,all_three_videos=media,decoded_frames_total=978,visually_reviewed_encoded_frames={str(p.relative_to(BASE)):bind(p) for p in reviewed},visual_observation='Flat/ramp/bank terrain visible and distinct; same exact physicaltop mesh in N/S0, colored a–d stations, units correct, support truth versus inference separate, B-only shaping/unmodifiedA explicit. Goalhold retained; terminal emittedcommandUNHELD.',final_reading_PDF=dict(path=str((reading/'I109-simple-terrain-findings.pdf').relative_to(BASE)),**bind(reading/'I109-simple-terrain-findings.pdf')),reading_source_figures={str(p.relative_to(BASE)):bind(p) for p in figures},reading_QA_scope='Allfour sourcefigurePNGs reviewed with positiveimageinkmargins; notoriginalPDF-rasterization. Priorstage01PDF/source retained.',reading_qualifications=bind(BASE/'analysis/reading_qualification.md'),numeric_agreement=dict(comparisons=comparison['comparisons'],max_discrepancy=comparison['maximum_numeric_discrepancy']),native_cases_pass_all12=True,S0_ramp_rotation_failure_preserved=True,scope='Alloriginalfrozenconsumerfilesunchanged. Lateranalysis-only helperbinding anddisplaycaption/path-APIwrappers registered and retained. Failedstaticrelativeassetcompile andfirstflatPathAPIsetup retained; no physicsretry or gate tuning.')
 (OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n')
 files={str(p.relative_to(BASE/'publication')):bind(p) for p in sorted((BASE/'publication').rglob('*')) if p.is_file() and '__pycache__' not in p.parts and 'scene' not in p.parts and 'static_compile_stage01' not in p.parts and 'static_compile_stage02' not in p.parts}
 (BASE/'publication/final_manifest.json').write_text(json.dumps(dict(files=files),indent=2)+'\n');print(json.dumps(dict(QA=str(OUT/'report.json'),frames=978,reviewed_frames=len(reviewed),final_PDF=report['final_reading_PDF'])))
if __name__=='__main__':main()
