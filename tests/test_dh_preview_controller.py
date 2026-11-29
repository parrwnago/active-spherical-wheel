"""Opt-in DH-preview controller (DHP-01/02): interface, information boundary and the new layers.

These check declared behaviour and arithmetic on the MuJoCo plant. The evidence
that the controller tracks better is the seed-ensemble campaign recorded in
docs/iterations/2026-11-28/dh-preview-controller/README.md, not these tests.
"""
from contextlib import contextmanager
from unittest.mock import patch

import mujoco
import numpy as np
import pytest

from spherical_wheel import mobility
from spherical_wheel.dh_preview import DEFAULT_SETTINGS, RUN_PARAMS, NativeGroundEstimate, bound_controller, run_params
from spherical_wheel.dh_preview.offroad_gap_control import EstimatedPlanePredictionPlant, MapFreePredictionPlant
from spherical_wheel.mirror import StateMirror
from spherical_wheel.offroad_control import OffroadController, OffroadParams
from spherical_wheel.offroad_experiments import Workspace, place_on_ground
from spherical_wheel.terrain import Terrain


@pytest.fixture(scope='module')
def workspace(tmp_path_factory):
    return Workspace(directory=tmp_path_factory.mktemp('dh_preview'))


@contextmanager
def no_terrain_map():
    """Fail on any terrain-map query made inside the block."""
    refuse = AssertionError('Map-free control touched a terrain map')
    with patch.object(Terrain, 'closest_point', side_effect=refuse), patch.object(Terrain, 'evaluate', side_effect=refuse):
        yield


def placed(workspace, case='flat_circle', seed=7, settings=None):
    kind, shape, duration, clockwise = mobility.CASES[case]
    plant = workspace.plant(mobility.terrain_for(kind, seed))
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    controller = bound_controller(path, settings)(plant, workspace.design, OffroadParams(**RUN_PARAMS), .3)
    place_on_ground(plant, controller, path.origin, .3)
    return plant, controller, path


def step(plant, controller, path, count):
    for _ in range(count):
        xy, velocity, acceleration = path(float(plant.data.time))
        applied, diagnostics = controller.command(xy, velocity, acceleration)
        plant.step(applied)
        controller.after_step()
    return applied, diagnostics


def test_default_settings_are_the_evaluated_candidate():
    assert DEFAULT_SETTINGS == dict(heading=dict(heading_mode='graze', rest_speed_m_s=.02,
                                                 free_target_cap_rad_s=3.5, max_turn_rate=.06), slip={})


def test_control_never_reads_solver_forces_and_respects_bounds(workspace):
    plant, controller, path = placed(workspace)
    control = controller.recorder.command

    def guarded():
        # The solver contact is measured afterwards for the run log only.
        with patch.object(mujoco, 'mj_contactForce', side_effect=AssertionError('Control read a solved force')):
            return control()
    controller.recorder.command = guarded
    for _ in range(300):  # 1.5 s, including the start of the path at 1 s
        xy, velocity, acceleration = path(float(plant.data.time))
        applied, diagnostics = controller.command(xy, velocity, acceleration)
        assert np.all(np.isfinite(applied)) and np.all(np.abs(applied) <= plant.bounds+1e-12)
        assert set(diagnostics) >= {'requested', 'estimate', 'measurement', 'reference_quat'}
        plant.step(applied)
        controller.after_step()
    assert plant.snapshot()['tilt_rad'] < np.radians(15)


def test_traction_guard_leaves_a_rolling_shell_and_pulls_back_a_spinning_one(workspace):
    plant, controller, _ = placed(workspace)
    base = controller.inner.base
    base.command()
    assert base.slip_diagnostics == {}                      # at rest: rolling-consistent
    loaded = 0 if base.axial_offset() >= 0 else 1           # start phase +0.30 rad -> one shell carries the load
    plant.data.qvel[7+loaded] += 8.                         # spin the loaded shell off the ground-matching rate
    mujoco.mj_forward(plant.model, plant.data)
    command = base.command()
    deviation = base.slip_diagnostics[loaded]
    assert deviation > base.slip_threshold
    assert command[1+loaded] == pytest.approx(np.clip(-base.slip_gain*deviation, -.6, .6))


def test_heading_reference_uses_the_free_shell_to_oppose_yaw_rate(workspace):
    settings = dict(heading=dict(heading_mode='hold'), slip=None)   # no rest freeze, so the law acts at t=0
    plant, controller, _ = placed(workspace, settings=settings)
    base = controller.inner.base
    base.command()
    plant.data.qvel[5] += .2                                 # the platform starts to yaw
    mujoco.mj_forward(plant.model, plant.data)
    before = plant.data.qvel.copy()
    base.command()
    info = base.heading_diagnostics
    free = info['free_dof']
    column, unit = np.zeros(plant.model.nv), np.zeros(plant.model.nv)
    unit[5] = 1.
    mujoco.mj_mulM(plant.model, plant.data, column, unit)
    # Conserved yaw-row momentum: moving the free shell by dw changes the yaw rate by -(M5f/M55) dw.
    predicted = -column[free]/column[5]*(info['free_reference']-before[free])
    assert predicted*before[5] < 0


def test_graze_avoidance_stays_put_on_level_ground(workspace):
    plant, controller, path = placed(workspace)
    step(plant, controller, path, 1)
    base = controller.inner.base
    reference = base.heading_ref
    step(plant, controller, path, 60)
    assert not base.graze_turning
    assert base.heading_ref == reference


def test_graze_avoidance_turns_toward_the_fall_line_on_a_bank(workspace):
    plant, controller, path = placed(workspace, case='bank_circle')
    base = controller.inner.base
    start = base._psi()
    step(plant, controller, path, 60)
    assert base.graze_turning                               # 6 deg bank, fork y on the slope: the cap edge is grazed
    assert abs(base.heading_ref-start) > 0.               # the reference has started to turn
    normal = np.asarray(base.normal)
    fall_line = np.arctan2(normal[1], normal[0])
    distance = lambda angle: abs((angle-fall_line+np.pi/2) % np.pi-np.pi/2)
    assert distance(base.heading_ref) < distance(start)


def test_native_ground_estimate_reproduces_the_native_estimate(workspace, tmp_path):
    # Native hardware mode runs the closed loop on its own mirror; the wrapper,
    # on a second mirror, follows the same robot. Normals must agree exactly.
    kind, shape, duration, clockwise = mobility.CASES['bank_circle']
    plant = workspace.plant(mobility.terrain_for(kind, 7))
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    native = OffroadController(StateMirror(workspace.config, tmp_path/'native'), workspace.design,
                               OffroadParams(mode='hardware'), .3)
    place_on_ground(plant, native, path.origin, .3)
    mirror = StateMirror(workspace.config, tmp_path/'wrapper')
    mirror.follow(plant)
    estimate = NativeGroundEstimate(OffroadController(mirror, workspace.design, OffroadParams(mode='hardware'), .3))
    estimate.reset(.3)
    for _ in range(300):  # 1.5 s on the 6 deg bank, including the start of the path
        xy, velocity, acceleration = path(float(plant.data.time))
        native.plant.follow(plant)
        mirror.follow(plant)
        applied, diagnostics = native.command(xy, velocity, acceleration)
        estimate.update()
        np.testing.assert_array_equal(estimate.normal, diagnostics['estimate']['normal'])
        assert estimate.estimate['load_fraction'] == diagnostics['estimate']['load_fraction']
        plant.step(applied)
        native.after_step()


def test_map_free_mode_reads_no_terrain_and_no_solver_force(workspace):
    kind, shape, duration, clockwise = mobility.CASES['bank_circle']
    plant = workspace.plant(mobility.terrain_for(kind, 7))
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    mirror = workspace.mirror()
    with pytest.raises(ValueError):  # the map-free controller refuses the simulated plant
        bound_controller(path, ground='native_estimate')(plant, workspace.design, OffroadParams(**RUN_PARAMS), .3)
    controller = bound_controller(path, ground='native_estimate')(mirror, workspace.design,
                                                                  OffroadParams(**run_params('native_estimate')), .3)
    place_on_ground(plant, controller, path.origin, .3)
    assert controller.plant.terrain is None and isinstance(controller.inner.prediction, MapFreePredictionPlant)
    refuse = AssertionError('Map-free control touched a terrain map or a solved force')
    true_normals, used_normals = [], []
    for _ in range(300):
        xy, velocity, acceleration = path(float(plant.data.time))
        mirror.follow(plant)
        with patch.object(Terrain, 'closest_point', side_effect=refuse), \
                patch.object(Terrain, 'evaluate', side_effect=refuse), \
                patch.object(mujoco, 'mj_contactForce', side_effect=refuse):
            applied, diagnostics = controller.command(xy, velocity, acceleration)
        assert np.all(np.isfinite(applied)) and np.all(np.abs(applied) <= plant.bounds+1e-12)
        assert diagnostics['measurement'] is None and 'observed' in diagnostics
        used_normals.append(diagnostics['estimate']['normal'])
        true_normals.append(plant.ground['normal'].copy())
        plant.step(applied)
        controller.after_step()
    assert plant.snapshot()['tilt_rad'] < np.radians(15)
    # The estimate is not the map, but on this smooth bank it should be close to it.
    error = np.degrees(np.arccos(np.clip(np.sum(np.array(used_normals)*np.array(true_normals), axis=1), -1., 1.)))
    assert np.median(error) < 1.


def test_map_free_sampling_rolls_out_on_the_held_estimated_plane(workspace):
    # The original combined sampler without a map: one full plan (3 sides x 3
    # phase branches x 256 steps) must never touch a terrain map, and every
    # roll-out must run on the estimated plane and friction.
    kind, shape, duration, clockwise = mobility.CASES['bank_circle']
    plant = workspace.plant(mobility.terrain_for(kind, 7))
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    mirror = workspace.mirror()
    controller = bound_controller(path, ground='native_estimate', policy='sampling')(
        mirror, workspace.design, OffroadParams(**run_params('native_estimate')), .3)
    place_on_ground(plant, controller, path.origin, .3)
    sampler, estimate = controller.inner, controller.ground_estimate
    contact_off = int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    assert isinstance(sampler.prediction, EstimatedPlanePredictionPlant)
    assert mirror.model.opt.disableflags & contact_off and not sampler.prediction.model.opt.disableflags & contact_off
    # Only controller calls are guarded; the simulator itself steps on the terrain.
    for _ in range(10):
        xy, velocity, acceleration = path(float(plant.data.time))
        mirror.follow(plant)
        with no_terrain_map():
            applied, _ = controller.command(xy, velocity, acceleration)
        plant.step(applied)
    mirror.follow(plant)
    with no_terrain_map():
        estimate.update()
        sampler.plan()
    ground = sampler.prediction.ground
    np.testing.assert_allclose(ground['normal'], estimate.normal/np.linalg.norm(estimate.normal), atol=1e-15)
    assert ground['friction'] == estimate.estimate['friction']
    mocap = sampler.prediction._mocap
    np.testing.assert_array_equal(sampler.prediction.data.mocap_pos[mocap], ground['point'])  # held, not re-posed
    plan = sampler.diagnostics[-1]
    assert plan['selected_side'] in (0, 1, -1) and len(plan['branches']) == 3


def test_rest_yaw_damping_owns_the_free_shell_only_after_the_path(workspace):
    from spherical_wheel.dh_preview.native_heading import RestYawDampingController
    kind, shape, duration, clockwise = mobility.CASES['flat_circle']
    plant = workspace.plant(mobility.terrain_for(kind, 7))
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    mirror = workspace.mirror()
    controller = RestYawDampingController(mirror, workspace.design, OffroadParams(mode='hardware'), .3)
    native = OffroadController(StateMirror(workspace.config, workspace.directory/'native_mirror'), workspace.design,
                               OffroadParams(mode='hardware'), .3)
    place_on_ground(plant, controller, path.origin, .3)
    native.plant.follow(plant)
    native.reset(.3)
    plant.data.qvel[5] = .15                                 # residual platform yaw
    mujoco.mj_forward(plant.model, plant.data)
    rest = np.zeros(2)
    mirror.follow(plant)
    native.plant.follow(plant)
    before, _ = controller.command(path.origin, rest, rest)   # at rest BEFORE the path: unchanged native
    np.testing.assert_array_equal(before, native.command(path.origin, rest, rest)[0])
    controller.command(path.origin, np.array([.1, 0.]), rest)  # the path has run ...
    controller.command(path.origin, rest, rest)                # ... and stopped
    assert not controller._resting()                           # a momentary stop is not rest
    mirror.data.time += controller.rest_hold_s                 # the reference stays slow
    applied, _ = controller.command(path.origin, rest, rest)
    shells = controller._damped_shells()
    assert shells and np.any(controller.last_rest_damping)
    vertical = float(mirror.data.xmat[controller.carrier_id].reshape(3, 3)[2, 0])
    for index in shells:
        # Reaction -t*axis opposes the yaw rate: the damping torque has the sign of yaw*vertical.
        assert controller.last_rest_damping[index]*vertical*plant.data.qvel[5] > 0
    plant.data.qvel[6+shells[0]] = 2*controller.free_speed_cap_rad_s   # a fast free shell is handed back
    mujoco.mj_forward(plant.model, plant.data)
    mirror.follow(plant)
    assert shells[0] not in controller._damped_shells()
