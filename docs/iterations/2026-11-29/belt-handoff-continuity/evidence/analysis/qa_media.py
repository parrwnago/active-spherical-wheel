"""Later QA receipt; verifies closed video metadata/schedules without simulation."""
import hashlib
import json
from pathlib import Path
from datetime import datetime,timezone
b=Path(__file__).resolve().parents[1]
out=b/'publication/qa_stage01'
out.mkdir(exist_ok=False)
def bind(p):
 return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
reviewed=[b/'publication/event_stage01/decoded_0019_020.95s.jpg',b/'publication/event_stage01/decoded_0080_024.00s.jpg',b/'publication/full_stage01/decoded_0350_035.00s.jpg',b/'publication/full_stage01/decoded_0450_045.00s.jpg']
figures=[b/f'analysis/reading_qa_stage01/page_{i}.png' for i in range(1,5)]
results={}
for kind in ['full','event']:
 p=b/f'publication/{kind}_stage01'
 m=json.loads((p/'metadata.json').read_text())
 schedule=json.loads((p/'display_schedule.json').read_text())
 expected=451 if kind=='full' else 81
 assert len(schedule)==m['video']['frames']==expected and m['video']['all_frames_decoded']
 assert all(v['passed'] for v in m['geometry_checks'].values())
 for row in schedule:
  for panel in row['panels']:
   assert abs(panel['physical_time_s']-panel['recorded_pose_time_s'])<1e-8
   assert panel['source_row']==round(row['physical_time_s']/.005)
   assert panel['terminal_new_command_unheld']==(abs(row['physical_time_s']-45)<1e-8)
 results[kind]=dict(metadata=bind(p/'metadata.json'),frames=expected,all_frames_decoded=True,all_pose_clock_schedule_rows_verified=True,geometry_checks=m['geometry_checks'],video=m['video'])
report=dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),result='PASS',new_physical_episodes_in_media=0,total_decoded_video_frames=532,video=results,visually_reviewed_encoded_frames={str(p.relative_to(b)):bind(p) for p in reviewed},visual_observation='Readable panels, shared physical clock/camera, actual pressure vs inference separate; matching/alpha/slew and raw/nativeclip/usedspeed visible. Departure and goalhold retained. Terminal45s newcommand labelledUNHELD.',reading_source_figures_visually_reviewed={str(p.relative_to(b)):bind(p) for p in figures},PDF_scope='Original fourpagePDF preserved. SourcefigurePNG review recreates unchanged generator, notoriginalPDF rasterization; pdftoppm unavailable exit127 retained. OriginalplotPNG/PDF available forlargeplotlabels.',additional_reading_qualification=dict(path=str((b/'analysis/reading_qualification.md').relative_to(b)),**bind(b/'analysis/reading_qualification.md')),world_z_qualification='Final2sworldZangularmaxworsens.047639→.113657rad/s; requiredfullnormimproves.296092→.114371butstillfails.05. No settledrotationclaim.',source_scope='Frozen primary03/independent03/media02 unchanged; lateranalysisreading/QA source not physical/controller source.',receipt_setup_correction='Initial inline receipt attempt had else81 syntax error before any output; spacing corrected only, no source metric gate or physics change.')
(out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
manifest={str(p.relative_to(b/'publication')):bind(p) for p in sorted((b/'publication').rglob('*')) if p.is_file() and '__pycache__' not in p.parts and 'scene' not in p.parts}
(b/'publication/final_manifest.json').write_text(json.dumps({'files':manifest},indent=2)+'\n')
print(json.dumps({'media_QA':str(out/'report.json'),'frames':532,'reviewed_frames':len(reviewed),'source_reading_pages':4}))
