"""Clearly later display-only caption wrapper; frozen I109 renderer stays untouched.

The sole runtime-source change spells out X(m) versus cross Y(mm). Frame grids,
poses, camera, physical mesh, metrics and controller/physics source are unchanged.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,sys,types
BASE=Path(__file__).resolve().parents[1];ROOT=BASE.parents[1]
ORIGINAL=BASE/'publication/render.py'
OLD="f'X / cross Y: {p[\"exact_qpos\"][i,0]:+.3f} / {1000*p[\"exact_qpos\"][i,1]:+.1f} mm'"
NEW="f'X (m) / cross Y (mm): {p[\"exact_qpos\"][i,0]:+.3f} / {1000*p[\"exact_qpos\"][i,1]:+.1f}'"
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--map',choices=['flat','ramp','bank'],required=True);ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();receipt=BASE/f'analysis/units_binding_{a.map}_stage01';receipt.mkdir(exist_ok=False);source=ORIGINAL.read_text();assert source.count(OLD)==1;modified=source.replace(OLD,NEW);assert modified.replace(NEW,OLD)==source
 registration=dict(iteration='I-109',utc=datetime.now(timezone.utc).isoformat(),wrapper_source=bind(Path(__file__)),frozen_original_source=bind(ORIGINAL),runtime_source_sha256=hashlib.sha256(modified.encode()).hexdigest(),new_arrays_read=False,caption_old=OLD,caption_new=NEW,scope='One display caption string replaced to specify units. Inherited frame/window/camera/pose/mesh code unchanged. No frozen file or physics is modified.',planned_output=str(a.output.resolve()))
 (receipt/'registration_before_video_arrays.json').write_text(json.dumps(registration,indent=2)+'\n');(receipt/'runtime_display_source.py').write_text(modified)
 module=types.ModuleType('i109_later_units_renderer');module.__file__=str(ORIGINAL.resolve());sys.modules[module.__name__]=module;exec(compile(modified,str(ORIGINAL.resolve()),'exec'),module.__dict__);inherited=module.sources();(receipt/'inherited_sources_before_video_arrays.json').write_text(json.dumps(inherited,indent=2)+'\n');module.run(a);assert bind(ORIGINAL)==registration['frozen_original_source'];assert module.sources()==inherited
 (receipt/'closure.json').write_text(json.dumps(dict(frozen_renderer_unchanged=True,only_caption_replaced=True,metadata=bind(a.output/'metadata.json'),video_source_qualification='Frozenrendererplusdeclaredlaterunitcaptionwrapper; runtimecopyretained.'),indent=2)+'\n')
if __name__=='__main__':main()
