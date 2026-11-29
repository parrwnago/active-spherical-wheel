"""Posthoc G encoded stills around actual tilt and later angular/acceleration peaks."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import imageio_ffmpeg
from PIL import Image

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
VIDEO=HERE/'gap_stage01/gap_native_vs_G_full45s_2x.mp4'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')


def main():
    out=HERE/'gap_peak_review_stage01';out.mkdir(exist_ok=False)
    before=binding(VIDEO)
    save(out/'registered_before_decode.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},video={str(VIDEO.relative_to(ROOT)):before},
        selection='POSTHOC after completedGgates: frames383,410,421,422 at38.3,41.0,42.1,42.2s show maximumtilt38.285 and later angular42.130/acceleration42.180. No newrender/physics/gate.',
        registered_full_movie_unchanged=True))
    reader=imageio_ffmpeg.read_frames(str(VIDEO),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(reader);saved=[];count=0
    assert meta['size']==(1600,1080) and meta['fps']==20
    for i,data in enumerate(reader):
        count=i+1
        if i in [383,410,421,422]:
            name=f'encoded_{i:04d}_{.1*i:06.2f}s.jpg';Image.frombytes('RGB',meta['size'],data).save(out/name,quality=95);saved.append(name)
    assert count==451 and binding(VIDEO)==before
    save(out/'receipt.json',dict(iteration='I-95',posthoc=True,decoded_frames=451,frames_saved=saved,video_unchanged=True,
        scope='This decode overlaps original451frameQA; not additional uniquephysicalframes or trials. ActualGpeaks38.285/42.130/42.180 lie near sampledvideo38.3/42.1/42.2states; no interpolation.'))
    print(json.dumps(dict(output=str(out),frames=saved)))


if __name__=='__main__':main()
