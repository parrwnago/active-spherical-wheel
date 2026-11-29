"""I-94 separately registered posthoc tail showing later motion regressions.

The original27–42s movie/source remain unchanged. Render42.05–45s with the
same camera, then concatenate losslessly to show27–45s without duplicate42s.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import importlib.util
import json
import shutil
import subprocess
import sys
from unittest.mock import patch
import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('_i94_frozen_main_render', HERE/'render.py')
r = importlib.util.module_from_spec(spec); sys.modules[spec.name] = r; spec.loader.exec_module(r)
ORIGINAL = HERE/'completed_stage01'
TAIL = [42.05, 45.]
REGISTRATION = HERE/'registered_tail_stage02/registration.json'
original_sources = r.sources


def sources():
    values = original_sources()
    values[str(Path(__file__).resolve().relative_to(r.ROOT))] = r.binding(Path(__file__))
    return values


def configure():
    r.WINDOW = TAIL.copy(); r.REGISTRATION = REGISTRATION; r.sources = sources


def register():
    out = REGISTRATION.parent; out.mkdir(exist_ok=False)
    r.save(REGISTRATION, dict(iteration='I-94', utc=datetime.now(timezone.utc).isoformat(),
        source_bindings=sources(), selection_status='POSTHOC, chosen after primary outcome metrics',
        reason='Root reports later angular peak41.305s, acceleration42.040s and own-up error42.215s. Original27–42s clip misses latter peaks; extend review through45s.',
        original_physical_window_s=[27., 42.], added_physical_window_s=TAIL,
        extended_physical_window_s=[27., 45.], fps=r.FPS, speed=r.SPEED,
        added_frames=60, extended_frames=361, original_clip_will_be_preserved=True,
        no_new_simulation=True, camera='Exactly reuse original clip fixed camera and terrain bounds.',
        display_correction='Stage01 tail retained. Stage02 corrects45.000s terminal caption: emitted command is UNHELD and does not act after the final state.',
        input_data_read_in_this_registration=False, no_controller_acceptance_claim=True))
    shutil.copy2(Path(__file__), out/Path(__file__).name)
    print(json.dumps(dict(registration=str(REGISTRATION.relative_to(r.ROOT)), **r.binding(REGISTRATION))))


def decode(video, stage, prefix, expected, first):
    import imageio_ffmpeg
    from PIL import Image
    before = r.binding(video); reader = imageio_ffmpeg.read_frames(str(video), input_params=['-threads','1'], output_params=['-threads','1'])
    info = next(reader); assert info['fps'] == r.FPS and info['size'] == (r.WIDTH, r.HEIGHT)
    selected = {0, round((42.2-first)*r.FPS), expected-1}; count = 0; saved = []
    for i, pixels in enumerate(reader):
        count = i+1
        if i in selected:
            name = f'{prefix}_{i:04d}_{first+i/r.FPS:06.2f}s.jpg'
            Image.frombytes('RGB', info['size'], pixels).save(stage/name, quality=95); saved.append(name)
    assert count == expected and r.binding(video) == before
    assert abs(info['duration']-count/r.FPS) <= .03
    return dict(**before, frames=count, duration_s=info['duration'], all_frames_decoded=True, selected_frames=saved)


def run(args):
    configure(); assert len(r.moments()) == 60
    original_video = ORIGINAL/'gap_native_vs_hold_release_27_42s_1x.mp4'
    original_metadata = ORIGINAL/'metadata.json'
    original_schedule = ORIGINAL/'display_schedule.json'
    original_manifest = json.loads((ORIGINAL/'artifact_manifest.json').read_text())['files']
    for path in [original_video, original_metadata, original_schedule]: assert r.binding(path) == original_manifest[path.name]
    before = {str(path.relative_to(r.ROOT)): r.binding(path) for path in [original_video, original_metadata, original_schedule, ORIGINAL/'registered_before_arrays.json']}
    stage, allpaths, models, inputs = r.register_inputs(args)
    r.save(stage/'posthoc_original_clip_inputs.json', dict(selection_status='POSTHOC', source_registration=r.binding(REGISTRATION),
        original_clip_inputs=before, source='Existing clip is concatenated unchanged; added frames use same recorded45s poses.'))
    meta = json.loads(original_metadata.read_text()); camera_info = meta['fixed_shared_camera']
    i91 = r.module(r.I91, '_i94_tail_i91_orientation'); trusted = r.module(r.TRUSTED, '_i94_tail_trusted')
    geometry = r.module(r.GEOMETRY, '_i94_tail_geometry'); route = r.module(r.ROUTE, '_i94_tail_route')
    runs = {label: r.load(p, i91.orientation) for label, p in allpaths.items()}
    assert np.array_equal(runs['native']['log']['time_s'], runs['release']['log']['time_s'])
    for run in runs.values():
        run['log']['planned_xy'] = route.samples('eight')['xy_m'][::4]
        run['saved_native_up_error_deg'] = i91.orientation(run['log']['qpos'], run['log']['qvel'], runs['native']['log']['reference_quat'])['native_up_error_deg']
    low, high = np.asarray(camera_info['displayed_actual_reference_bounds_xy_m'])
    bounds = (float(low[0]-.8), float(high[0]+.8), float(low[1]-.8), float(high[1]+.8))
    from spherical_wheel.gazebo.mars import MarsYard
    from spherical_wheel.gazebo.mars_compare import replay_plant
    from spherical_wheel import offroad_view as viewer
    import mujoco, yaml, imageio.v2 as imageio
    from PIL import Image, ImageDraw
    config = yaml.safe_load(allpaths['native']['config'].read_text()); yard = MarsYard()
    camera = viewer._camera(camera_info['lookat'], camera_info['azimuth_deg'], camera_info['elevation_deg'], camera_info['distance_m'])
    np.testing.assert_array_equal(camera.lookat, camera_info['actual_lookat_m'])
    tail_video = stage/'posthoc_tail_42p05_45s_1x.mp4'; schedule = []
    def forbidden(*args, **kwargs): raise AssertionError('Posthoc display attempted dynamics integration')
    with patch.object(mujoco,'mj_step',forbidden), patch.object(mujoco,'mj_step1',forbidden), patch.object(mujoco,'mj_step2',forbidden):
        plant = replay_plant(config, yard, bounds, stage/'scene'); checks = geometry.robot_geometry_checks(models, plant.model, mujoco)
        option = mujoco.MjvOption(); option.geomgroup[3:] = 0
        with mujoco.Renderer(plant.model,height=r.RENDER_HEIGHT,width=r.PANEL_WIDTH) as renderer:
            options = dict(fps=r.FPS,codec='libx264',macro_block_size=2,quality=None,ffmpeg_log_level='error',ffmpeg_params=['-crf','21','-preset','fast','-threads','2'])
            with imageio.get_writer(tail_video,**options) as writer:
                for i, moment in enumerate(r.moments()):
                    frame, panels = r.composite(float(moment), runs, plant, renderer, camera, option, viewer, trusted)
                    image = Image.fromarray(frame); draw = ImageDraw.Draw(image)
                    draw.rectangle((0,42,r.WIDTH,78),fill=(13,21,31))
                    draw.text((20,47),'POSTHOC EXTENSION to show later motion | recorded Gazebo / DART | native rim rule restored after40s',font=trusted.font(18),fill=(245,200,130))
                    if abs(float(moment)-45.) < 1e-8:
                        for left in [0,r.PANEL_WIDTH]:
                            draw.rectangle((left,925,left+r.PANEL_WIDTH-1,963),fill=(13,21,31))
                            draw.text((left+13,930),'Terminal state: last emitted command UNHELD; no later physics.',font=trusted.font(16),fill=(224,183,110))
                    writer.append_data(np.asarray(image)); schedule.append(dict(frame=i,physical_time_s=float(moment),posthoc_extension=True,panels=panels))
                    if i in [0,3,59]: image.save(stage/f'pose_{moment:06.2f}s.jpg',quality=95)
                    if i%20 == 0: print(json.dumps(dict(posthoc_tail_frame=i,physical_time_s=float(moment))),flush=True)
    tail_decoded = decode(tail_video,stage,'tail_decoded',60,TAIL[0])
    concat = stage/'concat_inputs.txt'
    with concat.open('x') as f:
        f.write("file '"+str(original_video.resolve())+"'\n")
        f.write("file '"+str(tail_video.resolve())+"'\n")
    import imageio_ffmpeg
    extended = stage/'gap_native_vs_hold_release_27_45s_1x_posthoc.mp4'
    command = [imageio_ffmpeg.get_ffmpeg_exe(),'-v','error','-f','concat','-safe','0','-i',str(concat),'-c','copy',str(extended)]
    completed = subprocess.run(command,capture_output=True,text=True,check=True)
    extended_decoded = decode(extended,stage,'extended_decoded',361,27.)
    old_schedule = json.loads(original_schedule.read_text()); assert len(old_schedule) == 301
    combined = old_schedule+[dict(row,frame=i+301) for i,row in enumerate(schedule)]
    clock = np.array([row['physical_time_s'] for row in combined]); assert len(clock) == 361 and clock[0] == 27 and clock[-1] == 45
    np.testing.assert_allclose(np.diff(clock),.05,atol=1e-14,rtol=0)
    for name, expected in {**inputs, **before}.items(): assert r.binding(r.ROOT/name) == expected
    assert json.loads(REGISTRATION.read_text())['source_bindings'] == sources()
    r.save(stage/'display_schedule.json',combined)
    r.save(stage/'metadata.json',dict(iteration='I-94',selection_status='POSTHOC tail after seeing late-regression metrics',
        original_clip_preserved=True,original_clip_binding=before[str(original_video.relative_to(r.ROOT))],
        added_window_s=TAIL,extended_window_s=[27.,45.],tail_video=tail_decoded,extended_video=extended_decoded,
        dimensions=[r.WIDTH,r.HEIGHT],fps=r.FPS,speed=r.SPEED,geometry_checks=checks,same_original_camera=camera_info,
        concatenation='Original301frames + new60frames; no duplicate42.00s, streamcopy with no reencoding of original clip.',
        display_correction='45.000s terminal emitted command labelled UNHELD; firsttail source/video retained asstage01.',
        no_new_simulation=True,no_controller_acceptance_claim=True))
    r.save(stage/'artifact_manifest.json',dict(files={str(p.relative_to(stage)):r.binding(p) for p in sorted(stage.rglob('*')) if p.is_file() and 'scene' not in p.relative_to(stage).parts}))
    print(json.dumps(dict(output=str(stage),extended_video=extended_decoded)))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--register-only',action='store_true')
    p.add_argument('--native',type=Path);p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path)
    args=p.parse_args()
    if args.register_only: register()
    else:
        assert args.native and args.candidate and args.output
        run(args)
