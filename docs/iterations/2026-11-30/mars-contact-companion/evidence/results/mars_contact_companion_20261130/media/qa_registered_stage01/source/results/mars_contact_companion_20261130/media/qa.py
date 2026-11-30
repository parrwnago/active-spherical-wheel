"""Post-encode I115 full decode/frame-clock/decoded-scene quality evidence."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import argparse,json
import numpy as np
from PIL import Image
import common

PRODUCT_DIRS={'full':common.BASE/'publication/full_stage01','normal_diagnostic':common.BASE/'publication/normal_diagnostic_stage01'}
SELECTED={'full':[0,31,2632,3038,3089,5263,5313],'normal_diagnostic':[0,154,356,600]}

def main(a):
    import imageio.v2 as imageio
    config=json.loads((common.HERE/'config.json').read_text())
    inputs=[common.HERE/'registered_stage04/registration.json',common.BASE/'audit/derived_stage01/points.npz',common.BASE/'audit/derived_stage01/report.json',common.BASE/'protocol/design_scope_stage01.json']
    for product,folder in PRODUCT_DIRS.items():
        prod=config['products'][product]
        inputs.extend([folder/'metadata.json',folder/prod['output'],common.BASE/f'publication/processes/{product}/observed_exit.json',common.ROOT/prod['source'],common.ROOT/prod['schedule']])
    reg=common.register('qa_registered_stage01',[Path(__file__),common.HERE/'common.py'],inputs,'After production closure; all-frame H264 decode, fixed frame counts/clocks, selected actual encoded scene comparisons/frames. No scientific metrics recalculated. Decoded source-scene equality is pre-encode only; reencoded difference measured explicitly.')
    common.verify(reg);common.verify(common.HERE/'registered_stage04/registration.json')
    out=a.out;out.mkdir(parents=True,exist_ok=False)
    payload={k:v for k,v in np.load(common.BASE/'audit/derived_stage01/points.npz',allow_pickle=False).items()}
    rows={int(row):i for i,row in enumerate(payload['source_row'])}
    products=[]
    for product,folder in PRODUCT_DIRS.items():
        prod=config['products'][product];metadata=json.loads((folder/'metadata.json').read_text())
        schedule=json.loads((common.ROOT/prod['schedule']).read_text())
        receipt=json.loads((common.BASE/f'publication/processes/{product}/observed_exit.json').read_text())
        assert receipt['actual_observed_exit_code']==0
        assert metadata['output']==common.digest(folder/prod['output'])
        reader=imageio.get_reader(str(folder/prod['output']),format='ffmpeg');vmeta=reader.get_meta_data();source=imageio.get_reader(str(common.ROOT/prod['source']),format='ffmpeg')
        selection=set(SELECTED[product]);comparisons=[];frames=[];count=0;motion=0;cards=0
        for index,pixels in enumerate(reader):
            assert pixels.shape==(1080,2160,3)
            entry=schedule[index]
            if entry['card']:cards+=1
            else:
                motion+=1;k=rows[int(entry['source_row'])]
                assert abs(float(payload['time_s'][k])-float(entry['physical_time_s']))<1e-7
                assert bool(payload['terminal_new_command_unheld'][k])==bool(entry['terminal_new_command_unheld'])
            if index in selection:
                image_path=out/f'{product}_encoded_{index:05d}.png';Image.fromarray(pixels).save(image_path)
                frames.append({'frame':index,'physical_time_s':entry['physical_time_s'],'card':entry['card'],'image':common.digest(image_path)})
                if not entry['card']:
                    original=source.get_data(index)
                    error=np.abs(pixels[90:900,:1560].astype(float)-original[90:900,:1560].astype(float))
                    comparisons.append({'frame':index,'mean_abs_level_error':float(error.mean()),'p99_abs_level_error':float(np.quantile(error,.99)),'max_abs_level_error':float(error.max()),'interpretation':'New H264 encoding of exact decoded-source scene inputs; not byte-identical encoded pixels.'})
            count+=1
        reader.close();source.close()
        assert count==len(schedule)==prod['frames']==metadata['frames']
        assert motion==prod['motion_frames'] and cards==prod['frames']-prod['motion_frames']
        assert abs(vmeta['fps']-prod['fps'])<1e-8
        assert abs(vmeta['duration']-count/prod['fps'])<.001
        products.append({'product':product,'path':str((folder/prod['output']).relative_to(common.ROOT)),'file':common.digest(folder/prod['output']),'all_frames_decoded':True,'frames':count,'motion_frames':motion,'endcard_frames':cards,'fps':vmeta['fps'],'duration_s':count/prod['fps'],'dimensions':[2160,1080],'actual_observed_exit_code':0,'schedule_unchanged':common.digest(common.ROOT/prod['schedule']),'source_scene_preencode_pixel_equality_all_motion_frames':True,'selected_reencoded_scene_difference':comparisons,'review_frames':frames,'no_physics':True})
    report={'iteration':'I-115','utc':common.utc(),'passed':True,'products':products,'decoded_frames':sum(p['frames'] for p in products),'no_new_physics':True,'no_controller_or_metric_changes':True,'scientific_application_result_unchanged':'I114 7/12 checks; full scheduled horizon reached and goal settled; transient failures retained','scope':'Display provenance/clock/encoding QA, not new estimator/control tests or forecast accuracy. Root visual review remains separate.'}
    common.write_json(out/'report.json',report)
    common.write_json(out/'artifact_manifest.json',{p.name:common.digest(p) for p in out.iterdir() if p.is_file()})
    print(json.dumps({'qa':str(out/'report.json'),'passed':True,'decoded_frames':report['decoded_frames']}),flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,default=common.BASE/'publication/qa_stage01');main(parser.parse_args())
