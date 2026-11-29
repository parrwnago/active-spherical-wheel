"""Later I111 media/hash/structure QA; no repeated dynamics or new gates."""
from pathlib import Path
import hashlib,json,re,shutil
from PIL import Image
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];out=BASE/'publication/qa_stage01';out.mkdir(exist_ok=False)
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
products=['full','focus'];stages=[BASE/'publication'/f'{p}_stage01' for p in products];reading=BASE/'analysis/findings_stage01';inputs=[BASE/'evaluation/completed_stage01/report.json',BASE/'verification/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',BASE/'analysis/map_math_stage01/report.json',BASE/'campaign/outputs_sealed.json',reading/'artifact_manifest.json',reading/'I111-coordinated-preview-findings.pdf']
for stage in stages:inputs += [stage/'metadata.json',stage/'display_schedule.json',stage/'artifact_manifest.json']
save(out/'registered_before_qa.json',dict(source=bind(Path(__file__)),inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},scope='Validate closed hashes/frame scheduling and inherited fulldecode receipts, inspect encoded selected frames, structurally inspect PDF. SourcePNG pages are not PDF rasterizations. No physical experiments or metric changes.'))
primary=json.loads(inputs[0].read_text());ind=json.loads(inputs[1].read_text());comparison=json.loads(inputs[2].read_text());assert comparison['all_agree'] and ind['all_reference_policy_integrity_pass'];assert primary['paired']['P_promising_for_further_study'] is False;media={}
for product,stage,count,lo,hi,step in zip(products,stages,[326,161],[0.,5.],[32.5,13.],[.1,.05]):
 m=json.loads((stage/'metadata.json').read_text());schedule=json.loads((stage/'display_schedule.json').read_text());assert m['video']['frames']==count and m['video']['all_frames_decoded'] and m['video']['dimensions']==[2160,1080] and m['video']['fps']==20;assert len(schedule)==count
 for i,row in enumerate(schedule):
  expected=lo+i*step;assert abs(row['time_s']-expected)<1e-8 and row['frame']==i;assert len(row['panels'])==3
  for panel in row['panels']:assert not panel['censored'] and abs(panel['recorded_pose_s']-expected)<1e-8
 manifest=json.loads((stage/'artifact_manifest.json').read_text())
 for name,value in manifest.items():assert bind(stage/name)==value,name
 decoded=sorted(stage.glob('decoded_*.jpg'))
 for p in decoded:
  with Image.open(p) as im:im.load();assert im.size==(2160,1080)
 media[product]=dict(video=m['video'],physical_window_s=[lo,hi],schedule_rows=count,panels_per_frame=3,encoded_selected_images_decoded=len(decoded),closed_manifest_verified=True,manual_visual_review=['focus7.00s','focus10.50s','full32.50s'],top_mesh_exact=m['mesh_top_parity']['top_faces_exact'])
manifest=json.loads((reading/'artifact_manifest.json').read_text())
for name,value in manifest.items():assert bind(reading/name)==value,name
pdf=reading/'I111-coordinated-preview-findings.pdf';raw=pdf.read_bytes();page_count=len(re.findall(rb'/Type\s*/Page\b',raw));assert raw.startswith(b'%PDF-') and raw.rstrip().endswith(b'%%EOF') and page_count==4
for i in range(1,5):
 with Image.open(reading/f'page_{i}.png') as im:im.load();assert im.width>1500 and im.height>1000
shutil.copy2(BASE/'analysis/findings.py',out/'reading_source.py');save(out/'report.json',dict(passed=True,media=media,total_video_frames_decoded_by_frozen_renderers=487,source_png_pages_visually_reviewed=4,pdf=dict(structural_page_count=4,header_EOF_valid=True,rasterization_checked=False),qualification='All video frames decoded by frozen rendering processes; QA checks those closed receipts and decodes selected JPEGs, not a second full video decode. All4directsourcePNGpages visually inspected; no PDF renderer installed, so no rasterized-PDF visual claim.',frozen_sources_edited=False,physics_episodes=0))
save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()})
files={str(p.relative_to(BASE)):bind(p) for p in inputs+[out/'report.json',out/'artifact_manifest.json']}
for stage in stages:
 for p in stage.glob('*.mp4'):files[str(p.relative_to(BASE))]=bind(p)
save(BASE/'publication/final_manifest.json',dict(iteration='I-111',closed=True,cases=['bank_N','bank_C','bank_P'],case_coverage='Allactualexit0/full32.5s,no physicalfailure; Nall50parity; C/Pprefix verified; noapprovaloracceptance implied.',primary_benefit_passed=False,adopted=False,qa=str((out/'report.json').relative_to(BASE)),files=files));print(json.dumps(dict(qa=str(out/'report.json'),final_manifest=str(BASE/'publication/final_manifest.json'),video_frames=487,pdf_pages=4)))
