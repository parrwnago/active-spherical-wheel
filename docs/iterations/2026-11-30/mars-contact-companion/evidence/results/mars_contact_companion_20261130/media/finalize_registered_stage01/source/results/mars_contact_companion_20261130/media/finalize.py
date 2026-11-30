"""Close I115 publication after actual encoded-frame root review; no new analyses."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import argparse,json
import common

def main(a):
    qa=common.BASE/'publication/qa_stage01/report.json'
    cfg=json.loads((common.HERE/'config.json').read_text())
    inputs=[qa,common.BASE/'publication/qa_stage01/artifact_manifest.json',a.root_review,common.BASE/'publication/processes/qa/observed_exit.json',common.HERE/'registered_stage04/registration.json',common.BASE/'audit/derived_stage01/report.json',common.BASE/'audit/derived_stage01/points.npz',common.BASE/'protocol/root_media_go_stage01.json']
    source=[Path(__file__),common.HERE/'common.py']
    reg=common.register('finalize_registered_stage01',source,inputs,'After closed two-media production, actual OS exits, all-frame decode QA and root encoded-frame review. Close manifest only; no old I114 changes, physics or scientific metric recalculation.')
    common.verify(reg);common.verify(common.HERE/'registered_stage04/registration.json')
    report=json.loads(qa.read_text());assert report['passed'] and report['decoded_frames']==5915
    assert json.loads((common.BASE/'publication/processes/qa/observed_exit.json').read_text())['actual_observed_exit_code']==0
    videos=[]
    for p in report['products']:
        assert p['all_frames_decoded'] and p['actual_observed_exit_code']==0
        videos.append({'product':p['product'],'file':p['path'],'movie':p['file'],'frames':p['frames'],'motion_frames':p['motion_frames'],'endcard_frames':p['endcard_frames'],'fps':p['fps'],'duration_s':p['duration_s'],'all_frames_decoded':True,'no_new_physics':True,'explicitly_posthoc_diagnostic':p['product']=='normal_diagnostic'})
    manifest={'iteration':'I-115','utc':common.utc(),'status':'CLOSED','owned_media_writers_closed':True,'old_I114_immutable':True,'source_campaign':'I-114/mars_long_N','no_new_physics':True,'no_controller_or_estimator_change':True,'not_a_new_accuracy_or_causal_test':True,'scientific_result_unchanged':'I114 completed1052.595s,7/12applicationchecks; goalsettled with transientfailuresretained.','videos':videos,'qa_report':str(qa.relative_to(common.ROOT)),'root_review':str(a.root_review.relative_to(common.ROOT)),'field_audit':'results/mars_contact_companion_20261130/audit/derived_stage01/report.json','derived_payload':'results/mars_contact_companion_20261130/audit/derived_stage01/points.npz','preview_qualification':cfg['preview_semantics'],'source_scene_policy':cfg['source_scene_policy'],'files':{}}
    files=[]
    for folder in [common.BASE/'protocol',common.BASE/'audit',common.HERE,common.BASE/'publication']:
        files.extend(p for p in folder.rglob('*') if p.is_file() and p.name!='final_manifest.json')
    for p in sorted(set(files)):manifest['files'][str(p.relative_to(common.ROOT))]=common.digest(p)
    common.write_json(common.BASE/'publication/final_manifest.json',manifest)
    print('I115 publication CLOSED',flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--root-review',type=Path,required=True);main(parser.parse_args())
