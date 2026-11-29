"""I-94 short causal-probe comparison from recorded Gazebo poses only."""
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse
import hashlib
import importlib.util
import json
import os
import shutil
import sys
os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
OLD = ROOT / 'results/tangent_heading_routes_20261127'
I91 = ROOT / 'results/baseline_trajectory_suite_20261128/publication/render.py'
TRUSTED = OLD / 'publication/video_tools/render.py'
GEOMETRY = ROOT / 'results/path_progress_governor_20261128/publication/render.py'
ROUTE = OLD / 'runtime/route.py'
WIDTH, HEIGHT, PANEL_WIDTH, RENDER_HEIGHT = 1600, 1080, 800, 500
FPS, SPEED = 20, 1.
WINDOW = [27., 42.]
LABELS = {'native': 'Original native baseline', 'release': 'Moving rim-hold release: causal probe'}
REGISTRATION = HERE / 'registered_stage01/registration.json'


def binding(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''): h.update(block)
    return dict(bytes=Path(path).stat().st_size, sha256=h.hexdigest())


def clean(v):
    if isinstance(v, dict): return {str(k): clean(x) for k, x in v.items()}
    if isinstance(v, (tuple, list)): return [clean(x) for x in v]
    if isinstance(v, np.ndarray): return clean(v.tolist())
    if isinstance(v, np.generic): return clean(v.item())
    if isinstance(v, Path): return str(v)
    if isinstance(v, float) and not np.isfinite(v): return None
    return v


def save(path, value):
    with Path(path).open('x') as f:
        json.dump(clean(value), f, indent=2, sort_keys=True, allow_nan=False); f.write('\n')


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); sys.modules[name] = m; spec.loader.exec_module(m)
    return m


def moments():
    return WINDOW[0] + np.arange(round((WINDOW[1]-WINDOW[0])*FPS/SPEED)+1)*SPEED/FPS


def source_index(times, moment):
    index = int(np.argmin(abs(np.asarray(times)-moment)))
    if abs(float(times[index])-moment) > 1e-8:
        raise ValueError('Display moment must correspond to an exact recorded5ms pose')
    return index


def dependencies():
    return [Path(__file__).resolve(), I91, TRUSTED, GEOMETRY, ROUTE,
        *[ROOT/'src/spherical_wheel'/p for p in ['offroad_view.py', 'gazebo/mars_compare.py',
          'gazebo/mars.py', 'offroad.py', 'model.py', 'sim.py', 'terrain.py']]]


def sources(): return {str(p.relative_to(ROOT)): binding(p) for p in dependencies()}


def preregister():
    out = REGISTRATION.parent; out.mkdir(parents=True, exist_ok=False)
    save(REGISTRATION, dict(iteration='I-94', utc=datetime.now(timezone.utc).isoformat(),
        source_bindings=sources(), new_outcomes_read=False, physical_window_s=WINDOW,
        fps=FPS, speed=SPEED, frames=len(moments()), dimensions=[WIDTH, HEIGHT],
        selection='Inclusive27–42s from both45s prefixes; first/user35.4/last decoded frames. No outcome-selected cuts.',
        camera='One fixed shared camera from full displayed actual/reference extent; no body stabilization or time realignment.',
        boundary='Recorded Gazebo/DART poses only. MuJoCo display model; no dynamics/controller/observer replay.',
        telemetry='Current measurement/update telemetry labelled separately from preceding held commands. Truthpressure is lastsolve, not full5ms average.',
        no_controller_acceptance_claim=True))
    shutil.copy2(Path(__file__), out / 'render.py')
    print(json.dumps(dict(registration=str(REGISTRATION.relative_to(ROOT)), **binding(REGISTRATION))))


def paths(outer):
    inner = outer / 'child/campaign/runs/eight_p090_N'
    return dict(outer=outer, precision=inner/'precision.npz', rollout=inner/'rollout.npz',
                provenance=inner/'provenance.json', config=inner/'source_snapshot/config/model.yaml',
                outcome=outer/'outcome.json', holds=outer/'hold_rows.jsonl', manifest=outer/'artifact_manifest.json')


def register_inputs(args):
    pre = json.loads(REGISTRATION.read_text()); assert pre['source_bindings'] == sources()
    allpaths = {label: paths(path.resolve()) for label, path in [('native', args.native), ('release', args.candidate)]}
    bindings = {str(REGISTRATION.relative_to(ROOT)): binding(REGISTRATION)}; models = {}
    protocol_hash = None
    for label, p in allpaths.items():
        manifest = json.loads(p['manifest'].read_text())['files']
        outcome = json.loads(p['outcome'].read_text())
        assert outcome['iteration'] == 'I-94' and outcome['physical_horizon_reached'] and outcome['integrity_passed']
        assert outcome['actual_end_s'] == 45. and outcome['precision_rows'] == 9001 and not outcome['physical_failure']
        assert outcome['source_inputs_unchanged'] and outcome['no_full_route_completion_claim']
        if label == 'native': assert outcome['native_all79_prefix_exact'] is True
        if protocol_hash is None: protocol_hash = outcome['protocol_sha256']
        assert outcome['protocol_sha256'] == protocol_hash
        for key in ['precision', 'rollout', 'provenance', 'config', 'outcome', 'holds']:
            file = p[key]; assert binding(file) == manifest[str(file.relative_to(p['outer']))]
            bindings[str(file.relative_to(ROOT))] = binding(file)
        bindings[str(p['manifest'].relative_to(ROOT))] = binding(p['manifest'])
        prov = json.loads(p['provenance'].read_text()); models[label] = {}
        for key in ['mirror_xml', 'physical_sdf']:
            file = Path(prov['models'][key]).resolve(); assert file.is_relative_to(p['outer'])
            assert binding(file) == manifest[str(file.relative_to(p['outer']))]
            models[label][key] = str(file); bindings[str(file.relative_to(ROOT))] = binding(file)
    yard = ROOT/'assets/gazebo/third_party/leo_simulator-ros2/leo_gz_worlds/models/marsyard2021_terrain'
    for file in [yard/'dem/marsyard_terrain_hm.tif', *[yard/'meshes'/f'{p}.obj' for p in ['lava', 'rocks_big', 'rocks_medium']]]:
        bindings[str(file.relative_to(ROOT))] = binding(file)
    stage = args.output.resolve(); stage.mkdir(parents=True, exist_ok=False)
    save(stage/'registered_before_arrays.json', dict(iteration='I-94', utc=datetime.now(timezone.utc).isoformat(),
        source_bindings=sources(), inputs=bindings, raw_models=models, source_registration=binding(REGISTRATION),
        physical_window_s=WINDOW, fps=FPS, speed=SPEED, frames=len(moments()),
        evidence_scope='Two45s prefixes; displays27–42s only. No133s route/goal/settling acceptance.'))
    return stage, allpaths, models, bindings


def load(p, orientation):
    names = dict(time_s='time_s', qpos='exact_qpos', qvel='exact_qvel', reference_xy='exact_reference_xy',
        reference_quat='exact_reference_quat', desired_velocity='exact_reference_velocity_m_s',
        true_load='truth_patch_loads_N', inferred_load='exact_estimated_support_loads_N',
        previous_input='exact_previous_applied', new_input='exact_applied')
    with np.load(p['precision'], allow_pickle=False) as z: log = {key: z[value].copy() for key, value in names.items()}
    with np.load(p['rollout'], allow_pickle=False) as z:
        log['ground_height_m'] = z['ground_height_m'].astype(float)
        for key in ['time_s', 'qpos', 'qvel', 'reference_xy']: assert np.array_equal(z[key], log[key].astype(z[key].dtype))
    holds = [json.loads(line) for line in p['holds'].read_text().splitlines()]
    assert len(holds) == len(log['time_s']) == 9001 and abs(log['time_s'][-1]-45.) < 1e-8
    assert max(abs(row['time_s']-t) for row, t in zip(holds, log['time_s'])) < 1e-10
    signals = orientation(log['qpos'], log['qvel'], log['reference_quat'])
    return dict(log=log, holds=holds, signals=signals)


def composite(moment, runs, plant, renderer, camera, option, viewer, trusted):
    from PIL import Image, ImageDraw
    frame = Image.new('RGB', (WIDTH, HEIGHT), (13, 21, 31)); draw = ImageDraw.Draw(frame)
    part = 'RULE ABLATION WINDOW' if moment < 40.-1e-8 else 'AFTER NATIVE RULE RESTORED'
    draw.text((20, 10), f'I-94 | two-rim gap | shaft +0.9 rad | shared physical t={moment:06.2f}s | 1x', font=trusted.font(25), fill='white')
    draw.text((20, 47), 'Recorded Gazebo / DART poses | original rough-stress map site, yaw158deg then free heading | '+part, font=trusted.font(18), fill=(190, 205, 220))
    schedule = []
    for col, (label, run) in enumerate(runs.items()):
        log, signal, holds = run['log'], run['signals'], run['holds']; i = source_index(log['time_s'], moment)
        hold = holds[i]; left = col*PANEL_WIDTH
        pixels = viewer._draw(plant, renderer, log, i, camera, option, True)
        frame.paste(Image.fromarray(pixels), (left, 84)); draw = ImageDraw.Draw(frame)
        draw.rectangle((left, 84, left+PANEL_WIDTH-1, 119), fill=(15, 24, 34))
        draw.text((left+13, 87), LABELS[label], font=trusted.font(23), fill='white')
        real, inferred = log['true_load'][i], log['inferred_load'][i]
        lines = [f'Recorded state: {log["time_s"][i]:7.3f}s | ref error: {1000*np.linalg.norm(log["qpos"][i,:2]-log["reference_xy"][i]):6.1f}mm',
            f'XY speed / desired: {1000*np.linalg.norm(log["qvel"][i,:2]):6.2f} / {1000*np.linalg.norm(log["desired_velocity"][i]):6.2f}mm/s',
            f'Physical shell A / B pressure: {real[0]:6.2f} / {real[1]:6.2f}N',
            f'Physical belt A / B pressure: {real[2]:6.2f} / {real[3]:6.2f}N',
            f'Inferred shell A / B load: {inferred[0]:6.2f} / {inferred[1]:6.2f}N',
            f'Current update rim hold requested / passed: {"YES" if hold["native_hold_axis"] else "NO"} / {"YES" if hold["passed_hold_axis"] else "NO"}',
            f'Body tilt / own up error: {signal["tilt_deg"][i]:5.2f} / {signal["native_up_error_deg"][i]:5.2f}deg',
            f'Up error to saved native target: {run["saved_native_up_error_deg"][i]:5.2f}deg',
            f'Total platform angular speed: {signal["total_angular_deg_s"][i]:6.2f}deg/s',
            f'Preceding motor torques: '+', '.join(f'{v:+.3f}' for v in log['previous_input'][i,:3])+'Nm',
            'Preceding belt speeds: '+', '.join(f'{v:+.3f}' for v in log['previous_input'][i,3:])+'m/s']
        for row, line in enumerate(lines): draw.text((left+13, 602+row*29), line, font=trusted.font(18), fill=(230, 235, 241))
        draw.text((left+13, 930), 'Hold decision/new command computed at this state act afterward.', font=trusted.font(16), fill=(224, 183, 110))
        if col: draw.line((left, 84, left, 964), fill=(81, 94, 105), width=2)
        schedule.append(dict(panel=label, frame_time_s=moment, source_row=i, recorded_pose_time_s=float(log['time_s'][i]),
            native_hold_axis=hold['native_hold_axis'], passed_hold_axis=hold['passed_hold_axis'], intervention_active=hold['intervention_active']))
    draw.text((20, 980), 'Orange: shared planned path/current target | Cyan: recorded wheel-centre trail | fixed shared world-up camera', font=trusted.font(20), fill=(236, 190, 114))
    draw.text((20, 1017), 'Pressure is last-solve sampled contact, not a complete5ms force average. Same LQR, observer, gains and limits.', font=trusted.font(18), fill=(186, 199, 211))
    draw.text((20, 1050), 'MuJoCo display only. One45s causal probe, not an accepted controller or a full133s goal/settling demonstration.', font=trusted.font(17), fill=(166, 180, 193))
    return np.asarray(frame), schedule


def decode(video, stage):
    import imageio_ffmpeg
    from PIL import Image
    before = binding(video); reader = imageio_ffmpeg.read_frames(str(video), input_params=['-threads', '1'], output_params=['-threads', '1'])
    info = next(reader); count = 0; selected = {0, round((35.4-WINDOW[0])*FPS), len(moments())-1}; saved = []
    assert info['size'] == (WIDTH, HEIGHT) and info['fps'] == FPS
    for i, data in enumerate(reader):
        count = i+1
        if i in selected:
            name = f'decoded_{i:04d}_{WINDOW[0]+i/FPS:06.2f}s.jpg'
            Image.frombytes('RGB', info['size'], data).save(stage/name, quality=95); saved.append(name)
    assert count == len(moments()) and binding(video) == before
    assert abs(info['duration']-count/FPS) <= .03
    return dict(**before, decoded_frames=count, all_frames_decoded=True, duration_s=info['duration'], saved_frames=saved)


def run(args):
    stage, allpaths, models, inputs = register_inputs(args)
    i91 = module(I91, '_i94_i91_display_orientation'); trusted = module(TRUSTED, '_i94_trusted_display')
    geometry = module(GEOMETRY, '_i94_same_robot_geometry'); route = module(ROUTE, '_i94_display_route')
    runs = {label: load(p, i91.orientation) for label, p in allpaths.items()}
    assert np.array_equal(runs['native']['log']['time_s'], runs['release']['log']['time_s'])
    for label, run in runs.items():
        run['log']['planned_xy'] = route.samples('eight')['xy_m'][::4]
        run['saved_native_up_error_deg'] = i91.orientation(run['log']['qpos'], run['log']['qvel'], runs['native']['log']['reference_quat'])['native_up_error_deg']
    points = np.concatenate([run['log'][key][(run['log']['time_s'] >= WINDOW[0]-1e-8)&(run['log']['time_s'] <= WINDOW[1]+1e-8), :2] for run in runs.values() for key in ['qpos', 'reference_xy']])
    low, high = points.min(axis=0), points.max(axis=0); centre = .5*(low+high); span = max(.5, float(np.max(high-low)))
    bounds = (float(low[0]-.8), float(high[0]+.8), float(low[1]-.8), float(high[1]+.8))
    from spherical_wheel.gazebo.mars import MarsYard
    from spherical_wheel.gazebo.mars_compare import replay_plant
    from spherical_wheel import offroad_view as viewer
    import mujoco, yaml, imageio.v2 as imageio
    assert len({binding(p['config'])['sha256'] for p in allpaths.values()}) == 1
    config = yaml.safe_load(allpaths['native']['config'].read_text()); yard = MarsYard()
    camera_info = dict(lookat=[float(centre[0]), float(centre[1]), float(yard.height(*centre)+.10)],
        azimuth_deg=23., elevation_deg=-32., distance_m=max(1.45, 1.9*span), displayed_actual_reference_bounds_xy_m=[low, high])
    camera = viewer._camera(camera_info['lookat'], 23., -32., camera_info['distance_m']); camera_info['actual_lookat_m'] = camera.lookat.copy()
    def forbidden(*args, **kwargs): raise AssertionError('Display attempted dynamics integration')
    schedule = []; video = stage/'gap_native_vs_hold_release_27_42s_1x.mp4'; selection = {0, round((35.4-WINDOW[0])*FPS), len(moments())-1}
    with patch.object(mujoco, 'mj_step', forbidden), patch.object(mujoco, 'mj_step1', forbidden), patch.object(mujoco, 'mj_step2', forbidden):
        plant = replay_plant(config, yard, bounds, stage/'scene'); checks = geometry.robot_geometry_checks(models, plant.model, mujoco)
        option = mujoco.MjvOption(); option.geomgroup[3:] = 0
        with mujoco.Renderer(plant.model, height=RENDER_HEIGHT, width=PANEL_WIDTH) as renderer:
            options = dict(fps=FPS, codec='libx264', macro_block_size=2, quality=None, ffmpeg_log_level='error',
                           ffmpeg_params=['-crf', '21', '-preset', 'fast', '-threads', '2'])
            with imageio.get_writer(video, **options) as writer:
                for i, moment in enumerate(moments()):
                    frame, panels = composite(float(moment), runs, plant, renderer, camera, option, viewer, trusted)
                    writer.append_data(frame); schedule.append(dict(frame=i, physical_time_s=float(moment), panels=panels))
                    if i in selection: imageio.imwrite(stage/f'pose_{moment:06.2f}s.jpg', frame, quality=95)
                    if i%50 == 0: print(json.dumps(dict(frame=i, physical_time_s=float(moment))), flush=True)
    decoded = decode(video, stage)
    for name, expected in inputs.items(): assert binding(ROOT/name) == expected
    assert json.loads(REGISTRATION.read_text())['source_bindings'] == sources()
    save(stage/'display_schedule.json', schedule)
    save(stage/'metadata.json', dict(iteration='I-94', video=decoded, fps=FPS, speed=SPEED, physical_window_s=WINDOW,
        dimensions=[WIDTH, HEIGHT], geometry_checks=checks, fixed_shared_camera=camera_info,
        source='Recorded Gazebo/DART poses; MuJoCo rendering only.', no_full_route_acceptance_claim=True))
    save(stage/'artifact_manifest.json', dict(files={str(p.relative_to(stage)): binding(p) for p in sorted(stage.rglob('*')) if p.is_file() and 'scene' not in p.relative_to(stage).parts}))
    print(json.dumps(dict(output=str(stage), video=decoded)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__); parser.add_argument('--register-only', action='store_true')
    parser.add_argument('--native', type=Path); parser.add_argument('--candidate', type=Path); parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.register_only: preregister()
    else:
        if any(v is None for v in [args.native, args.candidate, args.output]): parser.error('native, candidate and output required')
        run(args)
