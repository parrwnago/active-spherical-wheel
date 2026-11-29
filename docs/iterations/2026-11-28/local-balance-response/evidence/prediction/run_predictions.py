"""I90 one-step private local-plane predictions from closed native measurements.

No Gazebo process, live controller, observer update or gain redesign is run.
Only start-row measurements/current inferred contact and the command emitted
at that row are supplied. Actual endpoint states belong to separate scoring.
"""
from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
import argparse
import hashlib
import json
import traceback

import mujoco
import numpy as np

from spherical_wheel.contact import _clipped_floor_filter
from spherical_wheel.offroad import install_terrain_contact
from spherical_wheel.predictive_model import EstimatedPlanePredictor

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
I89 = ROOT/'results/holding_feedforward_probe_20261128'
I82 = ROOT/'results/current_belt_capacity_20261128'
NATIVE = I89/'campaign/runs/N/child/campaign/runs/eight_m100_N'
PRECISION = NATIVE/'precision.npz'
ROLLOUT = NATIVE/'rollout.npz'
MODEL_DIR = I82/'campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror'
MODEL = MODEL_DIR/'model_offroad.xml'
CONFIG = MODEL_DIR/'model_config.json'
SETTINGS = dict(iteration='I-90', model='existing_EstimatedPlanePredictor',
    start_tick=21104, stop_tick_exclusive=21150, expected_anchors=46,
    control_dt_s=.005, physics_dt_s=.001, horizon_s=.005,
    max_plane_offset_m=.003, calibration_iterations=20,
    operating_bounds=[1.5, .6, .6, .6, .6], design_belt_cap_m_s=.3,
    plane_point_source='exact_estimated_contact_point_m',
    normal_source='exact_estimated_normal',
    load_source='sum(exact_estimated_support_loads_N)',
    friction_source='rollout.estimated_friction',
    calibration_command='exact_previous_applied',
    forecast_command='exact_applied',
    future_endpoint_supplied_to_current_prediction=False, true_contacts_or_terrain_supplied=False,
    no_anchor_exclusion=True)
FIELDS = ('time_s', 'exact_qpos', 'exact_qvel', 'exact_previous_applied',
    'exact_applied', 'exact_estimated_normal', 'exact_estimated_contact_point_m',
    'exact_estimated_support_loads_N')
PROXIES = ('shell_A_smooth', 'shell_B_smooth', 'belt_A_smooth', 'belt_B_smooth')


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''): h.update(block)
    return h.hexdigest()


def binding(path): return dict(bytes=Path(path).stat().st_size, sha256=sha(path))


def clean(value):
    if isinstance(value, dict): return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)): return [clean(v) for v in value]
    if isinstance(value, np.ndarray): return clean(value.tolist())
    if isinstance(value, np.generic): return clean(value.item())
    if isinstance(value, float) and not np.isfinite(value): return None
    return value


def save(path, value):
    with Path(path).open('x') as stream:
        json.dump(clean(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def source_binding():
    paths = [Path(__file__).resolve(), HERE/'test_run_predictions.py',
        ROOT/'src/spherical_wheel/predictive_model.py',
        ROOT/'src/spherical_wheel/offroad.py', ROOT/'src/spherical_wheel/contact.py',
        ROOT/'src/spherical_wheel/offroad_experiments.py']
    return {str(p.relative_to(ROOT)): sha(p) for p in paths}


def check_registration(path):
    value = json.loads(Path(path).read_text())
    if value.get('iteration') != 'I-90' or value.get('prediction_settings') != SETTINGS:
        raise ValueError('I90 prediction settings do not match the root registration')
    for key in ('source_sha256', 'input_sha256'):
        for name, expected in value[key].items():
            if sha(ROOT/name) != expected: raise ValueError('Registered file changed: '+name)
    for name, expected in source_binding().items():
        if value['source_sha256'].get(name) != expected:
            raise ValueError('Prediction dependency absent from source binding: '+name)
    settings_name = str((HERE/'settings.json').relative_to(ROOT))
    if value['input_sha256'].get(settings_name) != sha(HERE/'settings.json'):
        raise ValueError('Prediction settings file absent from registered inputs')
    seal = json.loads((I89/'campaign/outputs_sealed.json').read_text())
    for path in (PRECISION, ROLLOUT):
        if binding(path) != seal['files'][str(path.relative_to(I89))]:
            raise ValueError('I89 closed native input binding differs: '+str(path))
    return value


def anchor_indices(times):
    """Choose only the46 declared command starts, not scored endpoints."""
    times = np.asarray(times, float)
    if times.ndim != 1 or not np.isfinite(times).all():
        raise ValueError('Finite one-dimensional native clock required')
    ticks = np.arange(SETTINGS['start_tick'], SETTINGS['stop_tick_exclusive'])
    if len(ticks) != SETTINGS['expected_anchors']: raise AssertionError('Bad registered anchor count')
    indices = np.searchsorted(times, ticks*.005-1e-8)
    if np.any(indices >= len(times)) or not np.allclose(times[indices], ticks*.005, atol=1e-8, rtol=0):
        raise ValueError('Native clock does not contain every registered start')
    if not np.array_equal(np.diff(indices), np.ones(len(indices)-1, dtype=int)):
        raise ValueError('Registered starts are not consecutive native calls')
    return indices


def load_start_inputs(precision, rollout):
    # Explicit allowlists prevent accidental physical-contact or target fields.
    with np.load(precision, allow_pickle=False) as z:
        times = z['time_s']; indices = anchor_indices(times)
        start = {key: z[key][indices].copy() for key in FIELDS}
    with np.load(rollout, allow_pickle=False) as z:
        logtime = z['time_s'][indices].copy()
        friction = z['estimated_friction'][indices].copy()
    # save_run casts all float64 logarrays (including time) tofloat32. These
    # are the same pre-command rows; require that exact serialization identity,
    # not a widened tolerance, interpolation or shifted nearest-neighbour row.
    if not np.array_equal(logtime, start['time_s'].astype(logtime.dtype)):
        raise AssertionError('Rollout/current-state serialized clock differs')
    clock_alignment = dict(same_index_serialization_identity=True,
        precision_time_dtype=str(start['time_s'].dtype), rollout_time_dtype=str(logtime.dtype),
        max_clock_quantization_difference_s=float(np.max(abs(logtime-start['time_s']))),
        serialization_source='offroad_experiments.save_run casts float64 arrays to float32',
        no_interpolation_or_row_shift=True)
    for name, shape in [('exact_qpos', (46, 10)), ('exact_qvel', (46, 9)),
            ('exact_previous_applied', (46, 5)), ('exact_applied', (46, 5)),
            ('exact_estimated_normal', (46, 3)), ('exact_estimated_contact_point_m', (46, 3)),
            ('exact_estimated_support_loads_N', (46, 4))]:
        if start[name].shape != shape or not np.isfinite(start[name]).all():
            raise ValueError('Invalid selected start input '+name)
    if friction.shape != (46,) or not np.isfinite(friction).all() or np.any(friction < 0):
        raise ValueError('Current estimated friction must be finite and nonnegative')
    if np.any(start['exact_estimated_support_loads_N'] < 0): raise ValueError('Negative estimated support load')
    if np.any(abs(start['exact_applied']) > np.asarray(SETTINGS['operating_bounds'])+1e-12):
        raise ValueError('Recorded held input exceeds declared operating bounds')
    start.update(source_index=indices, estimated_friction=friction, clock_alignment=clock_alignment)
    return start


def model_fingerprint(model):
    h = hashlib.sha256()
    for name in ('body_mass', 'body_inertia', 'body_ipos', 'body_iquat', 'geom_contype',
            'geom_conaffinity', 'geom_user', 'geom_friction', 'actuator_ctrlrange',
            'actuator_ctrllimited', 'dof_damping', 'dof_armature'):
        h.update(name.encode()); h.update(np.asarray(getattr(model, name)).tobytes())
    h.update(np.asarray(model.opt.gravity).tobytes())
    h.update(np.asarray([model.opt.timestep, int(model.opt.disableflags)], float).tobytes())
    return h.hexdigest()


def model_setup(model, predictor, config):
    rows = {}
    for name in ('floor', *PROXIES):
        geom = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name))
        if geom < 0: raise AssertionError('Missing required contact geometry '+name)
        rows[name] = dict(id=geom, source_contype=int(model.geom_contype[geom]),
            source_conaffinity=int(model.geom_conaffinity[geom]),
            source_user=model.geom_user[geom].copy(),
            private_contype=int(predictor.model.geom_contype[geom]),
            private_conaffinity=int(predictor.model.geom_conaffinity[geom]),
            private_user=predictor.model.geom_user[geom].copy())
    flag = int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    assert int(model.opt.disableflags) & flag
    assert not int(predictor.model.opt.disableflags) & flag
    assert config['contact']['mode'] == 'analytic_clipped_floor'
    assert all(rows[name]['source_contype'] == 1 and rows[name]['source_conaffinity'] == 2 for name in PROXIES)
    assert rows['floor']['source_user'][0] == 1
    assert mujoco.get_mjcb_contactfilter() is _clipped_floor_filter
    floorbody = int(model.geom_bodyid[rows['floor']['id']])
    assert int(model.body_mocapid[floorbody]) >= 0
    assert np.isclose(model.opt.timestep, SETTINGS['physics_dt_s'], atol=1e-15, rtol=0)
    assert (model.nq, model.nv, model.nu) == (10, 9, 3)
    visual = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'terrain_visual'))
    assert visual >= 0 and model.geom_contype[visual] == model.geom_conaffinity[visual] == 0
    return dict(model_xml=str(MODEL.relative_to(ROOT)), config=str(CONFIG.relative_to(ROOT)),
        runtime_install='install_terrain_contact(model, config) before private model copy',
        source_contact_disabled=True, private_contact_enabled=True,
        clipped_callback_matches_expected=True, floor_mocap_id=int(model.body_mocapid[floorbody]),
        nq=model.nq, nv=model.nv, nu=model.nu, nbody=model.nbody, ngeom=model.ngeom,
        timestep_s=float(model.opt.timestep), geometry=rows,
        model_config_design_belt_cap_m_s=float(config['actuation']['belt_speed_limit_m_s']),
        operating_bounds=SETTINGS['operating_bounds'], source_fingerprint=model_fingerprint(model),
        no_live_terrain=True, hfield_visual_contact_masks_zero=True)


def make_predictor():
    config = json.loads(CONFIG.read_text())
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    if not install_terrain_contact(model, config): raise AssertionError('Clipped contact installer inactive')
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    wrapper = SimpleNamespace(model=model, bounds=np.asarray(SETTINGS['operating_bounds'], float), last_input=np.zeros(5))
    predictor = EstimatedPlanePredictor(wrapper, max_plane_offset_m=SETTINGS['max_plane_offset_m'],
        calibration_iterations=SETTINGS['calibration_iterations'])
    setup = model_setup(model, predictor, config)
    return wrapper, predictor, setup


def one_prediction(wrapper, predictor, row):
    """Fit under previousinput, then predict under the current heldinput."""
    wrapper.last_input[:] = row['previous_applied']
    args = [np.array(row[k], copy=True) for k in ('qpos', 'qvel', 'normal', 'point')]
    original = [a.tobytes() for a in args]
    source_before = model_fingerprint(wrapper.model)
    calibration = predictor.update(*args, row['load_N'], friction=row['friction'],
        command=wrapper.last_input)
    assert np.array_equal(predictor._known_input, row['previous_applied'])
    qnext, vnext = predictor.transition(args[0], args[1], row['held_command'], SETTINGS['horizon_s'])
    if [a.tobytes() for a in args] != original: raise AssertionError('Prediction mutated start arguments')
    if model_fingerprint(wrapper.model) != source_before: raise AssertionError('Prediction mutated source model')
    if not np.array_equal(wrapper.last_input, row['previous_applied']): raise AssertionError('Prediction changed previous-input mirror')
    return qnext, vnext, dict(calibration, calibration_command=np.array(predictor._known_input, copy=True),
        transition_command=np.array(row['held_command'], copy=True),
        frozen_plane_point=predictor._plane_point.copy(), frozen_plane_normal=predictor.normal.copy(),
        source_model_unchanged=True, start_arguments_unchanged=True)


def run(args):
    registration = check_registration(args.registration)
    if args.preflight_only:
        print(json.dumps(dict(iteration='I-90', preflight_passed=True, predictions_run=False, settings=SETTINGS)))
        return
    if not args.run or args.output is None: raise ValueError('Use --run --output NEW to execute the registered predictions')
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    save(out/'registered_before_arrays.json', dict(iteration='I-90', utc=datetime.now(timezone.utc).isoformat(),
        registration=str(args.registration.resolve().relative_to(ROOT)), registration_sha256=sha(args.registration),
        source_sha256=source_binding(), input_sha256={str(p.relative_to(ROOT)): sha(p) for p in (PRECISION, ROLLOUT, MODEL, CONFIG)},
        start_input_fields=list(FIELDS), rollout_fields=['time_s', 'estimated_friction'],
        future_endpoint_values_used_for_current_prediction=False, selected_start_rows_only=True, new_Gazebo_process=False))
    start = load_start_inputs(PRECISION, ROLLOUT)
    wrapper, predictor, setup = make_predictor(); save(out/'model_setup.json', setup)
    count = len(start['time_s']); qnext = np.full((count, 10), np.nan); vnext = np.full((count, 9), np.nan)
    success = np.zeros(count, bool); calibration = []
    for i, time in enumerate(start['time_s']):
        row = dict(qpos=start['exact_qpos'][i], qvel=start['exact_qvel'][i],
            normal=start['exact_estimated_normal'][i], point=start['exact_estimated_contact_point_m'][i],
            load_N=float(np.sum(start['exact_estimated_support_loads_N'][i])),
            friction=float(start['estimated_friction'][i]), previous_applied=start['exact_previous_applied'][i],
            held_command=start['exact_applied'][i])
        try:
            qnext[i], vnext[i], fit = one_prediction(wrapper, predictor, row)
            success[i] = True
            calibration.append(dict(time_s=float(time), source_index=int(start['source_index'][i]), success=True, **fit))
        except Exception:
            calibration.append(dict(time_s=float(time), source_index=int(start['source_index'][i]), success=False,
                failure=traceback.format_exc(), anchor_retained=True))
    np.savez_compressed(out/'predictions.npz', time_s=start['time_s'], source_index=start['source_index'],
        end_time_s=start['time_s']+SETTINGS['horizon_s'], start_qpos=start['exact_qpos'], start_qvel=start['exact_qvel'],
        previous_applied=start['exact_previous_applied'], held_command=start['exact_applied'],
        estimated_normal=start['exact_estimated_normal'], estimated_point=start['exact_estimated_contact_point_m'],
        estimated_load_N=start['exact_estimated_support_loads_N'].sum(axis=1), estimated_friction=start['estimated_friction'],
        predicted_qpos=qnext, predicted_qvel=vnext, prediction_success=success)
    save(out/'calibration.json', dict(iteration='I-90', rows=calibration, every_anchor_retained=True,
        fit_success_is_not_an_accuracy_gate=True))
    save(out/'metadata.json', dict(iteration='I-90', settings=SETTINGS, engine='private MuJoCo local-plane prediction',
        mujoco_version=mujoco.__version__, source_engine='recorded Gazebo/DART native N',
        future_target_states_contacts_commands_supplied=False, single_step_reset_each_anchor=True,
        affine_drift='Nonlinear held-command transition retains all nominal drift; no zero-equilibrium substitution.',
        scope='46 one-step5ms predictions, not a multistep closed-loop or gain-stability validation.',
        current_friction_clock_alignment=start['clock_alignment'],
        point_source=SETTINGS['plane_point_source'], runtime_model_setup=setup,
        source_root_registration_sha256=sha(args.registration)))
    check_registration(args.registration)
    if model_fingerprint(wrapper.model) != setup['source_fingerprint']: raise AssertionError('Source model changed during audit')
    save(out/'outcome.json', dict(iteration='I-90', all_anchors_attempted=True, anchors=count,
        successful_predictions=int(success.sum()), failed_predictions=int((~success).sum()),
        source_and_inputs_unchanged=True, endpoint_comparisons_performed=False, future_endpoint_values_used_for_current_prediction=False, new_Gazebo_physics=False,
        controller_changed=False, no_gain_redesign=True))
    save(out/'artifact_manifest.json', dict(files={p.name: binding(p) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(dict(output=str(out.relative_to(ROOT)), anchors=count, successful_predictions=int(success.sum()),
        failed_predictions=int((~success).sum()), source_and_inputs_unchanged=True)), flush=True)
    if not success.all(): raise SystemExit(2)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--registration', type=Path, required=True); ap.add_argument('--output', type=Path)
    ap.add_argument('--run', action='store_true'); ap.add_argument('--preflight-only', action='store_true')
    run(ap.parse_args())


if __name__ == '__main__': main()
