"""Read-only input video, new saved PNGs for first root visual review."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import argparse,json
from PIL import Image
import common

def main(a):
    import imageio.v2 as imageio
    cfg=json.loads((common.HERE/'config.json').read_text())['products'][a.product]
    movie=a.media_dir/cfg['output']
    reg=common.register(a.registration,[Path(__file__),common.HERE/'common.py'],[movie,a.media_dir/'metadata.json',common.BASE/f'publication/processes/{a.product}/observed_exit.json'],
        'Actual closed encoded video keyframes for root visual review, before final all-frame QA; no original files changed, no science calculation.')
    common.verify(reg);a.out.mkdir(parents=True,exist_ok=False)
    reader=imageio.get_reader(str(movie),format='ffmpeg');rows=[]
    for index in a.frames:
        im=reader.get_data(index);p=a.out/f'encoded_{index:05d}.png';Image.fromarray(im).save(p)
        rows.append({'frame':index,'image':common.digest(p)})
    reader.close();common.write_json(a.out/'report.json',{'utc':common.utc(),'video':common.digest(movie),'actual_encoded':True,'frames':rows})
    print(json.dumps({'out':str(a.out),'frames':a.frames}))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--product',required=True,choices=['full','normal_diagnostic']);p.add_argument('--media-dir',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--registration',required=True);p.add_argument('--frames',nargs='+',type=int,required=True);main(p.parse_args())
