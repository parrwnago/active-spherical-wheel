"""I115 companion, exact encoded-I114 left scene + synchronized contact diagram."""
import sys
sys.dont_write_bytecode=True
import os
os.environ.setdefault('MUJOCO_GL','egl')
from pathlib import Path
import argparse,json,time,hashlib
from unittest.mock import patch
import numpy as np
from PIL import Image,ImageDraw
import common
from underbody import Underbody,font,GREEN,MAGENTA,GOLD,WHITE,DARK,PATCHES
REG=common.HERE/'registered_stage04/registration.json'
MODEL=common.ROOT/'results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/gazebo/mirror/model.xml'
PAYLOAD=common.BASE/'audit/derived_stage01/points.npz'
AUDIT=common.BASE/'audit/derived_stage01/report.json'


def sources():return [Path(__file__),common.HERE/'common.py',common.HERE/'underbody.py',common.HERE/'config.json']

def inputs():
    cfg=json.loads((common.HERE/'config.json').read_text())
    fixed=[MODEL,*sorted((MODEL.parent/'meshes').glob('*.obj')),common.BASE/'protocol/design_scope_stage01.json',PAYLOAD,AUDIT,common.BASE/'audit/derive.py',common.BASE/'audit/derived_stage01/registered_before_arrays.json',common.BASE/'audit/derived_stage01/field_schema.json']
    for product in cfg['products'].values():fixed.extend(common.ROOT/product[k] for k in ('source','schedule'))
    return list(dict.fromkeys(fixed))

def register():
    common.register(REG.parent.name,sources(),inputs(),
        'Post-record I115 display only; original I114 encoded left scene reused per frame, current-root underside panel with saved truth/observer and separately audited reconstructed native preview material mapping. Two products: original complete 2x schedule including 50 endcard frames, and explicit posthoc600–630s1x companion. No integration or controller/data/metric changes. Before own payload reads/production encoding; root smoke approval required for encode.')

def patch_table(draw,p,k):
    x=1580;y=645
    for xx,label in ((1580,'PATCH'),(1720,'ACTUAL N'),(1835,'OBS. N'),(1950,'PREP'),(2035,'τ ms'),(2095,'STATE')):
        draw.text((xx,y),label,font=font(16),fill=(176,198,215))
    truth=p['truth_patch_load_N'][k];obs=p['observer_load_N'][k];weights=p['preview_saved_prep_weight'][k]
    for j,name in enumerate(PATCHES):
        yy=y+29+25*j
        draw.text((x,yy),name,font=font(19),fill=WHITE)
        for xx,value in ((1720,f'{truth[j]:5.2f}'),(1835,f'{obs[j]:5.2f}'),(1950,f'{weights[j]:.2f}')):
            draw.text((xx,yy),value,font=font(18),fill=WHITE)
        finite=np.all(np.isfinite(p['preview_mapped_current_world'][k,j]))
        shown=finite and (p['preview_exposed'][k,j] or weights[j]>0)
        tau=f'{p["preview_tau_s"][k,j]*1000:4.0f}' if shown else ' — '
        draw.text((2035,yy),tau,font=font(18),fill=GOLD if weights[j]>0 else (175,190,200))
        if shown:draw.text((2095,yy+3),'EXP' if p['preview_exposed'][k,j] else 'EDGE',font=font(13),fill=(175,190,200) if p['preview_exposed'][k,j] else GOLD)
    Underbody.glyph(draw,(1588,793),'circle',GREEN,9,3)
    draw.text((1608,780),'Actual equivalent mean; small rings = patch means',font=font(17),fill=GREEN)
    Underbody.glyph(draw,(1588,822),'cross',MAGENTA,8,3)
    draw.text((1608,809),'Observer equivalent mean',font=font(17),fill=MAGENTA)
    Underbody.glyph(draw,(1588,851),'diamond',GOLD,10,3)
    draw.text((1608,838),'Preview support candidate; thick = PREP > 0',font=font(17),fill=GOLD)
    Underbody.glyph(draw,(1588,880),'dashed_diamond',GOLD,10,3)
    draw.text((1608,867),'Dashed: prepared near edge, NOT exposed',font=font(17),fill=GOLD)
    valid=bool(p['truth_equivalent_valid'][k]) and bool(p['observer_equivalent_valid'][k])
    error=np.linalg.norm(p['truth_equivalent_world'][k]-p['observer_equivalent_world'][k])*1000 if valid else None
    draw.rectangle((1560,601,2160,630),fill=DARK)
    draw.text((1575,605),f'Current equivalent-point difference: {error:.2f} mm' if valid else 'Current equivalent-point difference: unavailable',font=font(17),fill=(190,207,221))

def panel(frame,underbody,p,k):
    draw=ImageDraw.Draw(frame)
    draw.rectangle((1560,80,2160,910),fill=DARK)
    draw.text((1580,87),'ACTUAL / OBSERVER / GEOMETRIC PREVIEW',font=font(18),fill='white')
    draw.text((1580,111),'SA / SB: shell A / B     BA / BB: belt A / B',font=font(16),fill=(180,200,215))
    frame.paste(underbody.display(p,k),(1560,130))
    patch_table(draw,p,k)
    if bool(p['terminal_new_command_unheld'][k]):
        draw.rectangle((1560,576,2160,601),fill=DARK)
        draw.text((1575,580),'Terminal preview: new command NOT held/applied',font=font(17),fill=GOLD)

def compose(source,underbody,p,k,entry,product,cfg):
    frame=Image.fromarray(np.asarray(source).copy());draw=ImageDraw.Draw(frame)
    t=float(entry['physical_time_s']);speed=cfg['products'][product]['speed']
    draw.rectangle((0,0,2160,89),fill=DARK)
    suffix='POSTHOC 600–630s DIAGNOSTIC' if product=='normal_diagnostic' else 'COMPLETE RECORDED TOUR'
    draw.text((18,10),f'I-115 | I-114 Mars contact companion | physical t={t:08.2f}s | {speed:g}× | {suffix}',font=font(27),fill='white')
    draw.text((18,48),'Recorded native LQR + momentum observer + inferred-contact feedforward | 36 planned reference corner stops | free body yaw',font=font(21),fill=(192,208,223))
    panel(frame,underbody,p,k)
    draw.rectangle((0,1008,2160,1080),fill=DARK)
    draw.text((18,1014),'Left: original recorded I-114 view. Right: X-ray contact diagram in current platform frame; simulator last-solve truth and saved observer means.',font=font(19),fill=(210,226,235))
    draw.text((18,1046),'Gold: reconstructed CV/local-plane preview ≤120ms, mapped to CURRENT patch pose (loaded mean glyphs >0.05N). Virtual supports ≠ future loaded contacts; PREP ≠ probability. No new physics.',font=font(18),fill=GOLD)
    result=np.asarray(frame)
    assert np.array_equal(result[90:900,:1560],np.asarray(source)[90:900,:1560]),'Left recorded scene changed in compositor'
    return result

def endcard(underbody,p,k):
    frame=Image.new('RGB',(2160,1080),DARK);draw=ImageDraw.Draw(frame)
    draw.text((60,55),'END OF RECORDED I-114 MARS ATTEMPT',font=font(39),fill='white')
    lines=['I-115 companion visualization — original experiment unchanged',
           'Complete recorded physical horizon: 1052.595 seconds',
           'Scheduled route completed; final goal hold settled.',
           'Application criteria: 7 / 12 passed; transient failures retained.',
           '36 planned reference stops; body yaw was not constrained.',
           'Green: saved last-solve load-weighted contact mean(s).',
           'Magenta: saved observer equivalent contact mean.',
           'Gold: reconstructed native geometric preview candidates.',
           'Preview uses constant velocity and estimated local plane only.',
           'Points mapped to current patch pose; not future load truth.',
           'No new physics, controller changes, or causal claims.']
    for j,line in enumerate(lines):draw.text((60,160+56*j),line,font=font(25),fill=(195,212,225))
    panel(frame,underbody,p,k)
    draw.text((60,845),'Right: final recorded state, held for this outcome card.',font=font(24),fill=WHITE)
    draw.text((60,905),'Original I-114 video and all scientific results are preserved.',font=font(25),fill=(235,192,115))
    return np.asarray(frame)

def load():
    common.verify(REG)
    cfg=json.loads((common.HERE/'config.json').read_text())
    p={k:v for k,v in np.load(PAYLOAD,allow_pickle=False).items()}
    return cfg,p

def lookup(p):
    return {int(row):i for i,row in enumerate(p['source_row'])}

def smoke(a):
    import imageio.v2 as imageio,mujoco
    cfg,p=load();product=a.product;product_cfg=cfg['products'][product]
    schedule=json.loads((common.ROOT/product_cfg['schedule']).read_text())
    index=min((i for i,e in enumerate(schedule) if not e['card']),key=lambda i:abs(schedule[i]['physical_time_s']-a.time))
    entry=schedule[index];k=lookup(p)[int(entry['source_row'])]
    out=a.out;out.mkdir(parents=True,exist_ok=False)
    reader=imageio.get_reader(str(common.ROOT/product_cfg['source']),format='ffmpeg')
    source=reader.get_data(index);reader.close()
    def forbidden(*aa,**kw):raise RuntimeError('No display integration')
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        u=Underbody(MODEL,cfg)
        composite=compose(source,u,p,k,entry,product,cfg)
        Image.fromarray(composite).save(out/'contact_companion_smoke.png')
        Image.fromarray(composite[:,1560:]).save(out/'contact_panel_smoke.png')
        Image.fromarray(endcard(u,p,int(np.argmax(p['source_row'])))).save(out/'outcome_card_layout_smoke.png')
        u.close()
    common.write_json(out/'report.json',{'utc':common.utc(),'mode':'single-frame pre-production smoke','product':product,'frame':index,'source_row':int(entry['source_row']),'physical_time_s':entry['physical_time_s'],'left_scene_input_pixels_equal':True,'no_physics':True,'payload_index':k,'root_full_encode_approval':False})
    print(json.dumps({'smoke':str(out),'physical_time_s':entry['physical_time_s'],'frame':index}))

def encode(a):
    import imageio.v2 as imageio,imageio_ffmpeg,mujoco
    cfg,p=load();product=a.product;product_cfg=cfg['products'][product]
    if not a.root_go or not a.root_go.is_file():raise RuntimeError('Root full encode GO receipt required')
    schedule=json.loads((common.ROOT/product_cfg['schedule']).read_text());lut=lookup(p)
    out=a.out;out.mkdir(parents=True,exist_ok=False)
    common.write_json(out/'start.json',{'utc':common.utc(),'root_go':common.digest(a.root_go),'registration':common.digest(REG),'product':product})
    output=out/product_cfg['output'];reader=imageio.get_reader(str(common.ROOT/product_cfg['source']),format='ffmpeg')
    writer=imageio.get_writer(str(output),fps=product_cfg['fps'],codec='libx264',macro_block_size=None,ffmpeg_log_level='error',quality=None,output_params=['-crf','19','-preset','medium','-pix_fmt','yuv420p','-movflags','+faststart'])
    started=time.monotonic();count=0;last_k=None;roi_digest=hashlib.sha256();motion=0
    def forbidden(*aa,**kw):raise RuntimeError('No display integration')
    with patch.object(mujoco,'mj_step',forbidden),patch.object(mujoco,'mj_step1',forbidden),patch.object(mujoco,'mj_step2',forbidden):
        u=Underbody(MODEL,cfg)
        try:
            for index,entry in enumerate(schedule):
                source=reader.get_data(index)
                if entry['card']:
                    assert last_k is not None
                    result=endcard(u,p,last_k)
                else:
                    k=lut[int(entry['source_row'])];last_k=k;motion+=1
                    assert abs(float(p['time_s'][k])-float(entry['physical_time_s']))<1e-7
                    result=compose(source,u,p,k,entry,product,cfg)
                    roi_digest.update(np.asarray(source)[90:900,:1560].tobytes())
                writer.append_data(result);count+=1
                if index%100==0:
                    common.write_json(out/'progress.json',{'utc':common.utc(),'frames':count,'expected':len(schedule),'elapsed_s':time.monotonic()-started})
                    print(f'{product} {count}/{len(schedule)}',flush=True)
            assert count==product_cfg['frames'] and motion==product_cfg['motion_frames']
        finally:writer.close();reader.close();u.close()
    common.write_json(out/'metadata.json',{'utc':common.utc(),'product':product,'frames':count,'motion_frames':motion,'endcard_frames':count-motion,'fps':product_cfg['fps'],'duration_s':count/product_cfg['fps'],'dimensions':cfg['dimensions'],'no_physics':True,'source_left_decoded_pixel_reuse_before_reencode':True,'source_left_motion_roi_sha256':roi_digest.hexdigest(),'encoding':'H264 CRF19; decoded input scene reused exactly, output is reencoded','elapsed_s':time.monotonic()-started,'output':common.digest(output),'source_video':common.digest(common.ROOT/product_cfg['source']),'schedule':common.digest(common.ROOT/product_cfg['schedule']),'payload':common.digest(PAYLOAD)})
    print(json.dumps({'closed':str(output),'frames':count,'exit':0}),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('mode',choices=['register','smoke','encode']);parser.add_argument('--product',choices=['full','normal_diagnostic'],default='full');parser.add_argument('--time',type=float,default=607.6);parser.add_argument('--out',type=Path);parser.add_argument('--root-go',type=Path);args=parser.parse_args()
    if args.mode=='register':register()
    elif args.mode=='smoke':smoke(args)
    else:encode(args)
