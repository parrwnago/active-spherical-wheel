"""Posthoc encoded stills around the root-reported32.120s R acceleration peak."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
import imageio_ffmpeg
from PIL import Image

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
VIDEO=HERE/'reference_stage01/reference_native_vs_R_full45s_2x.mp4'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')


def main():
    out=HERE/'reference_peak_review_stage01';out.mkdir(exist_ok=False)
    before=binding(VIDEO)
    save(out/'registered_before_decode.json',dict(iteration='I-95',utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)):binding(Path(__file__))},video={str(VIDEO.relative_to(ROOT)):before},
        selection='POSTHOC after root outcome audit: encoded frames321/322 at32.1/32.2physicalseconds bracket reported32.120s acceleration peak. No newrender/physics or gate.',
        registered_full_movie_unchanged=True))
    reader=imageio_ffmpeg.read_frames(str(VIDEO),input_params=['-threads','1'],output_params=['-threads','1']);meta=next(reader);saved=[];count=0
    assert meta['size']==(1600,1080) and meta['fps']==20
    for i,data in enumerate(reader):
        count=i+1
        if i in [321,322]:
            name=f'encoded_{i:04d}_{.1*i:06.2f}s.jpg';Image.frombytes('RGB',meta['size'],data).save(out/name,quality=95);saved.append(name)
    assert count==451 and binding(VIDEO)==before
    save(out/'receipt.json',dict(iteration='I-95',posthoc=True,decoded_frames=451,frames_saved=saved,video_unchanged=True,
        scope='This decode overlaps original451frameQA; not additional uniquephysicalframes or trials. Peak32.120s lies between sampledvideo32.1/32.2states; no interpolation.'))
    print(json.dumps(dict(output=str(out),frames=saved)))


if __name__=='__main__':main()
