"""Later closed-artifact I114 media/reading QA; no controller or experiment changes."""
from pathlib import Path
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'results/mars_long_demonstration_20261129'
PUB=BASE/'publication'

def bind(path):
    path=Path(path);h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())
def save(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(path):return json.loads(Path(path).read_text())

def main(a):
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    protocol=BASE/'protocol/frozen_stage01/protocol.json'
    case=BASE/'campaign/mars_long_N'
    primary=BASE/'evaluation/completed_stage01/report.json';independent=BASE/'verification/completed_stage01/report.json';comparison=BASE/'verification/comparison_stage01/report.json'
    dirs=[path.resolve() for path in a.media_dirs]
    reading=Path(__file__).resolve().parent
    exits={product:reading/'media_processes'/('poster_full_stage01' if product=='full' else 'normal_windows_stage01')/product/'observed_exit.json' for product in ['full','goal','grades','transition','cross_slope']}
    exits['diagnostic']=reading/'posthoc_process_stage01/observed_exit.json'
    inputs=[protocol,BASE/'campaign/outputs_sealed.json',primary,independent,comparison,case/'outcome.json',case/'lifecycle_receipt.json',case/'precision.npz',a.pdf_dir.resolve()/'artifact_manifest.json',a.raster_dir.resolve()/'report.json',a.raster_dir.resolve()/'artifact_manifest.json']
    inputs+=list(exits.values())
    for directory in dirs:inputs += [directory/name for name in ['registered_before_arrays.json','metadata.json','display_schedule.json','artifact_manifest.json']]
    save(out/'registered_before_read.json',dict(iteration='I-114',source=bind(Path(__file__)),inputs={str(path.relative_to(ROOT)):bind(path) for path in inputs},scope='Later closeddata/media/sourcebindings only. No newscoring/gates, renderer/sim changes or physicalretry. Fullvideos alreadydecoded byfrozenrenderer; QAchecks metadata/schedules/hashes/geometry andactualPDF rasters.'))
    shutil.copy2(Path(__file__),out/'source.py')
    p=load(protocol)
    for group in ['source_sha256','input_sha256']:
        for name,digest in p[group].items():assert bind(ROOT/name)['sha256']==digest,name
    r,v,c=load(primary),load(independent),load(comparison)
    assert r['iteration']==v['iteration']=='I-114' and c['all_agree'] and c['independent_integrity_pass'] and v['evidence_valid']
    assert len(r['performance_checks'])==12
    assert [(row['name'],row['limit'],row['passed']) for row in r['performance_checks']]==[(row['name'],row['limit'],row['passed']) for row in v['performance_checks']]
    outcome=load(case/'outcome.json');life=load(case/'lifecycle_receipt.json')
    assert outcome['recording_saved'] and outcome['integrity_passed'] and life['physical_close_succeeded'] and not life['close_errors']
    with np.load(case/'precision.npz',allow_pickle=False) as z:times=z['time_s'].copy()
    files={str(path.relative_to(ROOT)):bind(path) for path in inputs};videos=[];seen=[];posecount=0
    for directory in dirs:
        metadata=load(directory/'metadata.json');schedule=load(directory/'display_schedule.json');registration=load(directory/'registered_before_arrays.json')
        product=metadata['product'];seen.append(product);fps=10 if product=='full' else 20
        speed=2 if product=='full' else 1
        assert load(exits[product])['actual_observed_exit_code']==0
        movie=directory/f'mars_long_{product}_{speed}x.mp4'
        assert metadata['video']['all_frames_decoded'] and metadata['video']['fps']==fps and metadata['video']['dimensions']==[2160,1080]
        assert len(schedule)==metadata['video']['frames'] and metadata['video']['sha256']==bind(movie)['sha256']
        for name,value in load(directory/'artifact_manifest.json').items():assert bind(directory/name)==value,name
        for name,value in registration['inputs'].items():assert bind(ROOT/name)==value,name
        rows=[item for item in schedule if not item['card']];cards=[item for item in schedule if item['card']]
        assert len(rows)==metadata['recorded_pose_frames'] and len(cards)==metadata['endcard_frames']
        for index,item in enumerate(schedule):
            assert item['frame']==index
            if item['card']:assert item['source_row'] is None and item['physical_time_s'] is None
            else:
                row=item['source_row'];assert 0<=row<len(times) and abs(item['physical_time_s']-times[row])<1e-8
                assert item['terminal_new_command_unheld']==(row==len(times)-1);posecount+=1
        if rows:
            source=np.asarray([item['source_row'] for item in rows]);assert np.all(np.diff(source)>0)
            assert np.all(np.diff(source)<=(40 if product=='full' else 10))
        if product=='full':
            expected=np.arange(0,len(times),40,dtype=int)
            if expected[-1]!=len(times)-1:expected=np.r_[expected,len(times)-1]
            np.testing.assert_array_equal([item['source_row'] for item in rows],expected)
            assert rows[0]['source_row']==0 and rows[-1]['source_row']==len(times)-1 and len(cards)==50
        elif not rows:assert len(cards)==60 and metadata['requested_window_partially_unavailable']
        elif metadata['requested_window_partially_unavailable']:assert len(cards)==60 and rows[-1]['source_row']==len(times)-1
        else:assert not cards
        g=metadata['geometry'];assert g['physical_top']['top_faces_from_source_exact'] and not g['physical_top']['resampling'] and g['closed_display']['top_faces_exact']
        assert g['physical_top']['source_faces']==g['physical_top']['retained_faces']
        assert all(check['passed'] for check in g['robot_geometry'].values())
        for feature in g['native_features'].values():assert feature['original_world_pose_preserved'] and not feature['resampling']
        assert metadata['no_dynamics_stepping']
        videos.append(dict(product=product,file=str(movie.relative_to(ROOT)),movie=bind(movie),frames=len(schedule),recorded_pose_frames=len(rows),card_frames=len(cards),fps=fps,all_frames_decoded=True))
        files.update({str(path.relative_to(ROOT)):bind(path) for path in [movie,directory/'metadata.json',directory/'display_schedule.json',directory/'artifact_manifest.json']})
    assert set(seen)=={'full','goal','grades','transition','cross_slope','diagnostic'} and len(seen)==6
    posthoc=next(load(directory/'metadata.json') for directory in dirs if load(directory/'metadata.json')['product']=='diagnostic')
    selection=posthoc['later_posthoc_diagnostic']
    assert selection['selection_after_outcomes'] and selection['not_part_of_original_five_product_plan'] and selection['window_s']==[600.,630.]
    assert posthoc['video']['frames']==601
    pdf=a.pdf_dir.resolve()/'I114-long-Mars-demonstration.pdf';raster=load(a.raster_dir/'report.json')
    assert raster['passed'] and raster['actual_pdf_rendered'] and not raster['source_pngs_used_as_pdf_rasters'] and len(raster['pages'])==3 and raster['pdf']==bind(pdf)
    for directory in [a.pdf_dir.resolve(),a.raster_dir.resolve()]:
        for name,value in load(directory/'artifact_manifest.json').items():assert bind(directory/name)==value,name
    report=dict(iteration='I-114',passed=True,frozen_source_count=len(p['source_sha256']),frozen_input_count=len(p['input_sha256']),frozen_bindings_unchanged=True,physical_completed=outcome['physical_horizon_reached'],physical_failure=outcome['physical_failure'],application_passed=r['performance_passed'],application_checks_passed=sum(row['passed'] for row in r['performance_checks']),all12criteria_unchanged=True,videos=videos,predeclared_video_products=5,later_posthoc_diagnostic=selection,decoded_video_frames=sum(row['frames'] for row in videos),recorded_pose_frames=posecount,actual_pdf_raster_pages=3,final_pdf=bind(pdf),all_actual_attempts_and_unavailable_windows_retained=True,independent_numeric_agreement=True,comparison_scalars=c['scalar_comparisons'],comparison_arrays=c['common_signal_arrays'],no_controller_or_default_change=True,scope='Onegeometry-selected nativebaselineposter tour, not a controllerimprovement or generalterrainrobustness claim. Originalfivevideo products fixedbeforephysics; sixth600–630s diagnostic explicitlyselectedafteroutcomes toinspectworsttransient, not favorable/predeclaredcomparison. Per-legplannedreference stops are distinctfromactualrobot stops. Fullmap/viewcamera areoffline display, notcontrollerterrainperception. Framecounts aremediaQA, not tests.')
    save(out/'report.json',report);save(out/'artifact_manifest.json',{path.name:bind(path) for path in out.iterdir() if path.is_file()})
    files.update({str(path.relative_to(ROOT)):bind(path) for path in [pdf,a.raster_dir.resolve()/'report.json',a.raster_dir.resolve()/'artifact_manifest.json',out/'report.json',out/'artifact_manifest.json']})
    save(PUB/'final_manifest.json',dict(iteration='I-114',status='CLOSED',owned_writers_closed=True,physical_completed=outcome['physical_horizon_reached'],application_passed=r['performance_passed'],videos=videos,predeclared_video_products=5,later_posthoc_diagnostic=selection,pdf=str(pdf.relative_to(ROOT)),pdf_actual_raster_directory=str(a.raster_dir.resolve().relative_to(ROOT)),qa_report=str((out/'report.json').relative_to(ROOT)),files=files,earlier_setup_and_superseded_unrun_sources_preserved=True,curation_requires_root_go=True))
    print(json.dumps(dict(qa_report=str(out/'report.json'),final_manifest=str(PUB/'final_manifest.json'),videos=6,frames=report['decoded_video_frames'],application_passed=r['performance_passed'])))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--media-dirs',type=Path,nargs=6,required=True);parser.add_argument('--pdf-dir',type=Path,required=True);parser.add_argument('--raster-dir',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);main(parser.parse_args())
