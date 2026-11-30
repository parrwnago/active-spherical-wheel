"""Later final evidence QA; no controller, scoring, reference or physical experiment changes."""
from pathlib import Path
import hashlib,json,shutil
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1];PUB=BASE/'publication';OUT=PUB/'qa_stage01'
def bind(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
 return {'bytes':p.stat().st_size,'sha256':h.hexdigest()}
def save(p,x):
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(p):return json.loads(p.read_text())
def verify(p,expected):assert bind(p)==expected,str(p)
OUT.mkdir(exist_ok=False);paths=[BASE/'protocol/frozen_stage01/protocol.json',BASE/'campaign/outputs_sealed.json',BASE/'evaluation/completed_stage01/report.json',BASE/'verification/completed_stage01/report.json',BASE/'verification/comparison_stage01/report.json',PUB/'findings_stage03/artifact_manifest.json',PUB/'pdf_raster_stage02/report.json',PUB/'pdf_raster_stage02/artifact_manifest.json',BASE/'analysis/findings_layout_stage01/registered_before_reports.json',BASE/'analysis/findings_layout_stage01/closure.json',BASE/'analysis/template_cap_metrics_same_stage01/report.json',Path(__file__)]
for route in ['straight','s','eight']:
 for product in ['full','goal']:
  directory=PUB/f'{route}_{product}_stage01';paths.extend(directory/x for x in ['artifact_manifest.json','metadata.json','display_schedule.json','registered_before_arrays.json'])
save(OUT/'registered_before_read.json',{'scope':'Later QA of closed fixed artifacts and immutable bindings, not new performance metrics, thresholds or cases. Full videos already decoded by frozen renderer; QA checks closure metadata, recorded-pose schedules, original input hashes, geometry and selected decoded pixels. Actual PDF rasterization is separate from direct figure PNG previews.','source':bind(Path(__file__)),'inputs':{str(p.relative_to(ROOT)):bind(p) for p in paths}});shutil.copy2(Path(__file__),OUT/'source.py')
protocol=load(BASE/'protocol/frozen_stage01/protocol.json');changed=[]
for group in ['source_sha256','input_sha256']:
 for name,sha in protocol[group].items():
  if bind(ROOT/name)['sha256']!=sha:changed.append(name)
assert not changed,changed
r=load(BASE/'evaluation/completed_stage01/report.json');v=load(BASE/'verification/comparison_stage01/report.json');seal=load(BASE/'campaign/outputs_sealed.json');assert r['case_count']==9 and r['full_nine_case_suite'] and v['all_agree'] and v['independent_integrity_all_pass'];assert len(seal['jobs'])==9 and seal['all_predeclared_cases_retained'] and seal['no_retries'];assert len(r['lead_I109_all50_exact'])==50 and all(r['lead_I109_all50_exact'].values())
media=[];extras=[];all_bindings={str(p.relative_to(ROOT)):bind(p) for p in paths};poses=0
for route,end in [('straight',32.5),('s',56.),('eight',139.)]:
 route_metadata=[]
 for product,step in [('full',.1),('goal',.05)]:
  directory=PUB/f'{route}_{product}_stage01';meta=load(directory/'metadata.json');schedule=load(directory/'display_schedule.json');reg=load(directory/'registered_before_arrays.json');manifest=load(directory/'artifact_manifest.json');start=0 if product=='full' else end-10;frames=round((end-start)/step)+1;movie=directory/f'{route}_three_terrains_{product}_{"2x" if product=="full" else "1x"}.mp4'
  assert meta['physical_window_s']==[start,end] and meta['video']['frames']==frames and meta['video']['fps']==20 and meta['video']['all_frames_decoded'];assert meta['video']['dimensions']==[2160,1080] and len(schedule)==frames;assert meta['video']['sha256']==bind(movie)['sha256'];assert reg['route']==route and reg['product']==product and reg['frames']==frames
  for name,value in manifest.items():verify(directory/name,value)
  for name,value in reg['inputs'].items():verify(ROOT/name,value)
  for i,row in enumerate(schedule):
   t=start+i*step;assert row['frame']==i and abs(row['physical_time_s']-t)<1e-8;assert [x['terrain'] for x in row['panels']]==['flat','bank','mars']
   for panel in row['panels']:
    assert not panel['censored'];assert abs(panel['physical_time_s']-t)<1e-8 and abs(panel['recorded_pose_time_s']-t)<1e-7;assert panel['source_row']==round(t/.005);assert panel['terminal_new_command_unheld']==(i==frames-1);poses+=1
  for terrain,g in meta['geometry'].items():
   assert g['physical_top']['top_faces_from_source_exact'] and not g['physical_top']['resampling'] and g['closed_display']['top_faces_exact'] and g['analytic_heightfield_hidden'];assert all(x['passed'] for x in g['robot_geometry'].values())
   for feature in g['native_features'].values():assert feature['original_world_pose_preserved'] and not feature['resampling']
  route_metadata.append(meta);additional=sorted(str(p.relative_to(ROOT)) for p in directory.iterdir() if p.is_file() and p.name not in manifest and p.name!='artifact_manifest.json');extras.extend(additional)
  assert all(Path(p).name.startswith('review_crop_') for p in additional)
  media.append({'route':route,'product':product,'file':str(movie.relative_to(ROOT)),'frames':frames,'window_s':[start,end],'metadata':bind(directory/'metadata.json'),'movie':bind(movie),'all_frames_decoded':True});all_bindings.update({str(p.relative_to(ROOT)):bind(p) for p in [movie,directory/'metadata.json',directory/'artifact_manifest.json',directory/'display_schedule.json']})
 assert route_metadata[0]['camera']==route_metadata[1]['camera'];assert route_metadata[0]['geometry']==route_metadata[1]['geometry']
for directory in [PUB/'findings_stage03',PUB/'pdf_raster_stage02']:
 for name,value in load(directory/'artifact_manifest.json').items():verify(directory/name,value)
pdf=PUB/'findings_stage03/I113-baseline-trajectory-demonstrations.pdf';pdfqa=load(PUB/'pdf_raster_stage02/report.json');assert pdfqa['passed'] and pdfqa['actual_pdf_rendered'] and not pdfqa['source_pngs_used_as_pdf_rasters'];assert len(pdfqa['pages'])==4 and pdfqa['pdf']==bind(pdf)
for page in pdfqa['pages']:verify(PUB/f'pdf_raster_stage02/page_{page["page"]}.png',page['image'])
for source_page in [1,3,4]:assert bind(PUB/f'findings_stage02/page_{source_page}.png')==bind(PUB/f'findings_stage03/page_{source_page}.png')
review={'actual_pdf_pages':[str((PUB/f'pdf_raster_stage02/page_{i}.png').relative_to(ROOT)) for i in range(1,5)],'human_agent_visual_review':'All four actual PDFium rasters inspected: page 2 now has 3×1 equal-unit plots and outside legends; pages 1/3/4 byte-exact direct figure PNGs versus stage 02. Labels and all nine data traces retained.','encoded_eight_frames':[str((PUB/'eight_full_stage01/decoded_0650_0065.00s.jpg').relative_to(ROOT)),str((PUB/'eight_goal_stage01/decoded_0200_0139.00s.jpg').relative_to(ROOT))],'encoded_frame_review':'Encoded eight motion and final frames inspected: all terrain/robot poses, reference/actual traces and telemetry readable. Prior straight/S motion and final frames reviewed by root. Large-image viewer scaling artifacts were excluded by cropped source-versus-encoded review; no encoding correction was needed.','later_review_crops':extras,'source_pngs_distinct_from_pdf_rasters':True}
save(OUT/'visual_review.json',review)
report={'passed':True,'frozen_source_count':len(protocol['source_sha256']),'frozen_input_count':len(protocol['input_sha256']),'frozen_bindings_unchanged':True,'campaign_sealed_case_count':9,'all9_completed':True,'application_pass_count':sum(q['all_performance_checks_pass'] for q in r['cases'].values()) if all('all_performance_checks_pass' in q for q in r['cases'].values()) else sum(all(x['passed'] for x in q['performance_checks']) for q in r['cases'].values()),'application_failures_retained':True,'independent_all_agree':True,'comparison_scalars':len(v['rows']),'comparison_arrays':v['common_signal_arrays'],'lead_all50_exact':True,'videos':media,'decoded_video_frame_count':sum(x['frames'] for x in media),'recorded_panel_pose_count':poses,'all_video_windows_and_camera_geometry_matched':True,'actual_pdf_raster_page_count':4,'pdf':str(pdf.relative_to(ROOT)),'final_pdf':bind(pdf),'earlier_pdf_layout_stages_preserved':True,'later_qualifications':['Independent metadata-only validation correction: original generated templates .3m/s, live runtime cap .6m/s. Original invalid-evidence report preserved; every original numerical metric unchanged.','Later PDF page 1 explanatory text and page 2 display-only 3×1 layout correction. Stages 01/02 and their PDF raster QA preserved; all four final pages rasterized from actual PDF.'],'setup_command_note':'One preparatory command used unavailable unqualified python; no wrapper or scientific output was created. Reissued using existing .venv/bin/python. No source, experiment or numerical result affected.','scope':'Nine new native-baseline demonstrations, not a terrain-only causal comparison. No controller/reference/gain/default or performance criterion changed; no automatic adoption or old-gap causal claim. These frame counts are media QA, not test counts.'}
assert report['decoded_video_frame_count']==2881 and poses==8643 and report['application_pass_count']==5
save(OUT/'report.json',report);save(OUT/'artifact_manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});all_bindings.update({str(p.relative_to(ROOT)):bind(p) for p in [pdf,PUB/'pdf_raster_stage02/report.json',PUB/'pdf_raster_stage02/artifact_manifest.json',OUT/'report.json',OUT/'visual_review.json',OUT/'artifact_manifest.json']});save(PUB/'final_manifest.json',{'iteration':'I-113','status':'CLOSED','owned_writers_closed':True,'all9_cases_retained':True,'cases_completed':9,'application_pass_count':5,'videos':media,'pdf':str(pdf.relative_to(ROOT)),'pdf_actual_raster_directory':str((PUB/'pdf_raster_stage02').relative_to(ROOT)),'qa_report':str((OUT/'report.json').relative_to(ROOT)),'files':all_bindings,'qualified_independent_report':str((BASE/'verification/completed_stage01/report.json').relative_to(ROOT)),'comparison_report':str((BASE/'verification/comparison_stage01/report.json').relative_to(ROOT)),'source_and_prior_failed_stages_preserved':True,'curation_requires_parent_go':True});print(json.dumps({'qa_report':str(OUT/'report.json'),'final_manifest':str(PUB/'final_manifest.json'),'videos':len(media),'frames':sum(x['frames'] for x in media),'pdf':str(pdf),'application_pass_count':report['application_pass_count']}))
