#!/usr/bin/env python3
"""I-117: prepare and run isolated Gazebo native-controller recovery trials.

The prepare subcommand is geometry/configuration only. A worker runs one fresh
10 s Gazebo episode. No native controller code is modified. Use a fresh output
directory for every preparation/source stage and every physical attempt.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import traceback

import mujoco
import numpy as np

ROOT = next(p for p in Path(__file__).resolve().parents
            if (p / "config/model.yaml").is_file() and (p / "src/spherical_wheel").is_dir())
DEFAULT_CACHE = ROOT / "results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/flat/control_schedule.npz"
FAMILIES = ("shell_A", "shell_B", "belt_A", "belt_B")
PHASES = dict(shell_A=.3, shell_B=-1., belt_A=np.pi/2, belt_B=-1.6)
ANCHOR_PHASE = -1.
BOUNDS = np.array([1.5, .6, .6, .6, .6])
DESIGN_BOUNDS = np.array([1.5, .6, .6, .3, .3])
HORIZON = 10.
DT = .005
LIMITS = dict(tilt_deg=.5, goal_distance_m=.02, xy_speed_m_s=.02,
              angular_speed_rad_s=.05)
RESET_VELOCITY_LIMITS = dict(linear_norm_m_s=1e-4,
                             body_angular_norm_rad_s=2e-4,
                             internal_joint_max_abs_rad_s=.002)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def safe(value):
    if isinstance(value, dict):
        return {str(k): safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [safe(v) for v in value]
    if isinstance(value, np.ndarray):
        return safe(value.tolist())
    if isinstance(value, np.generic):
        return safe(value.item())
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def write(path, value):
    with Path(path).open("x") as stream:
        json.dump(safe(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")


def binding(path):
    path = Path(path).resolve()
    return dict(path=str(path.relative_to(ROOT)), bytes=path.stat().st_size, sha256=sha(path))


def perturb_pose(qpos, roll_deg, pitch_deg):
    qpos = np.array(qpos, copy=True)
    roll, pitch = np.deg2rad([roll_deg, pitch_deg])
    qx = np.array([np.cos(roll/2), np.sin(roll/2), 0., 0.])
    qy = np.array([np.cos(pitch/2), 0., np.sin(pitch/2), 0.])
    delta = np.empty(4)
    mujoco.mju_mulQuat(delta, qy, qx)
    mujoco.mju_mulQuat(qpos[3:7], qpos[3:7].copy(), delta)
    qpos[:3] = 0.
    return qpos


def initial_geometry(config, model, qpos):
    """Exact plane support heights for physical clipped proxies, rims and boxes.

    This uses the physical SDF model's analytic rim capsule construction, not
    MuJoCo contact forces. All requested starts require an exposed sphere patch;
    there is no automatic phase or tilt correction if that requirement fails.
    """
    from spherical_wheel.gazebo.model_sdf import rim_segments, RIM_CAPSULE_RADIUS
    from spherical_wheel.model import _fork_shapes
    data = mujoco.MjData(model)
    data.qpos[:] = qpos
    mujoco.mj_kinematics(model, data)
    radius = float(config["geometry"]["sphere_radius_m"])
    lowest = {}
    exposed = []
    for family in FAMILIES:
        geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, family+"_smooth")
        sign, lower, upper, _, _ = model.geom_user[geom, :5]
        body = int(model.geom_bodyid[geom])
        axis = data.xmat[body].reshape(3, 3)[:, 0]
        signed = float(sign * axis @ np.array([0., 0., -radius]))
        if lower-1e-12 <= signed <= upper+1e-12:
            exposed.append(family)
            lowest[family] = float(data.xpos[body, 2]-radius)
    if not exposed:
        raise ValueError("Initial state has no exposed spherical patch; no silent initial-state adjustment")
    starts, ends = rim_segments(config)
    for family, sign in (("shell_A", 1.), ("shell_B", -1.)):
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, family)
        rotation = data.xmat[body].reshape(3, 3)
        local = np.concatenate([starts, ends]) * np.array([sign, 1., 1.])
        world = local @ rotation.T + data.xpos[body]
        lowest[family+"_rims"] = float(world[:, 2].min()-RIM_CAPSULE_RADIUS)
    fork = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "fork")
    rotation = data.xmat[fork].reshape(3, 3)
    for shape in _fork_shapes(config):
        centre = data.xpos[fork] + rotation @ np.asarray(shape["pos"])
        half = np.asarray(shape["size"])/2
        lowest[shape["name"]] = float(centre[2]-abs(rotation[2]) @ half)
    height = -min(lowest.values())
    gaps = {key: value+height for key, value in lowest.items()}
    return dict(root_height_m=height, exposed_geometric_families=exposed,
                minimum_requested_clearance_m=min(gaps.values()),
                clearance_by_collision_group_m=gaps,
                rule="Lowest nonpenetrating plane pose from admitted sphere supports, exact physical rim capsules and fork boxes; no physical settling before release")


def number_tag(x):
    return ("p" if x >= 0 else "m") + f"{abs(int(x)):03d}"


def make_case_id(support, roll, pitch, rate):
    return f"{support}_r{number_tag(roll)}_p{number_tag(pitch)}_w{number_tag(rate)}"


def prepare(out, cache_path):
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    cache_path = cache_path.resolve()
    with np.load(cache_path, allow_pickle=False) as archive:
        cache = {key: archive[key].copy() for key in archive.files}
    metadata = json.loads(str(cache.pop("metadata_json").item()))
    provenance = metadata["provenance"]
    config = provenance["configuration"]
    assert config["simulation"]["control_interval_s"] == DT
    assert config["simulation"]["timestep_s"] == .001
    assert config["actuation"]["belt_speed_limit_m_s"] == .3
    model_path = cache_path.parent / "model.xml"
    assert sha(model_path) == provenance["model_xml_sha256"]
    assert mujoco.__version__ == provenance["mujoco_version"]
    for name, digest in provenance["source_sha256"].items():
        assert sha(ROOT / "src/spherical_wheel" / name) == digest, name
    model = mujoco.MjModel.from_xml_path(str(model_path))
    nominal = {}
    for family, phase in PHASES.items():
        candidates = [i for i in range(len(cache["phase_rad"]))
                      if ("belt_" if cache["regime_code"][i] else "shell_") +
                      ("B" if cache["side_code"][i] else "A") == family]
        i = min(candidates, key=lambda j: abs(cache["phase_rad"][j]-phase))
        nominal[family] = dict(index=i, phase_rad=float(cache["phase_rad"][i]),
                               qpos=cache["qpos"][i].tolist())
    cases = {}

    def add(family, roll, pitch, rate, view):
        cid = make_case_id(family, roll, pitch, rate)
        if cid in cases:
            cases[cid]["views"].append(view)
            return
        qpos = perturb_pose(nominal[family]["qpos"], roll, pitch)
        geometry = initial_geometry(config, model, qpos)
        qpos[2] = geometry["root_height_m"]
        assert family in geometry["exposed_geometric_families"], (cid, geometry)
        qvel = np.zeros(model.nv)
        qvel[3] = np.deg2rad(rate)  # MuJoCo free-joint angular velocity is body frame.
        cases[cid] = dict(case_id=cid, support=family, nominal_phase_rad=nominal[family]["phase_rad"],
                         roll_deg=roll, pitch_deg=pitch, roll_rate_deg_s=rate,
                         views=[view], nominal=(roll == pitch == rate == 0),
                         initial_qpos=qpos, initial_qvel=qvel, geometry=geometry,
                         nominal_height_correction_m=qpos[2]-nominal[family]["qpos"][2])
    for family in FAMILIES:
        for roll in range(-8, 9, 2):
            for pitch in range(-8, 9, 2):
                add(family, roll, pitch, 0, "tilt")
    for family in ("shell_A", "belt_A"):
        for roll in range(-8, 9, 2):
            for rate in range(-40, 41, 10):
                add(family, roll, 0, rate, "rate")
    assert len(cases) == 468
    source_paths = [Path(__file__).resolve(), *sorted((ROOT / "src/spherical_wheel").rglob("*.py")),
                    *sorted((ROOT / "gazebo/plugin").rglob("*.cc")),
                    *sorted((ROOT / "gazebo/physics").rglob("*.cc"))]
    source_bindings = []
    for path in source_paths:
        relative = path.relative_to(ROOT)
        destination = out / "source" / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, destination)
        source_bindings.append(binding(path))
    shutil.copyfile(cache_path, out / "historical_control_schedule.npz")
    from spherical_wheel.offroad_control import OffroadParams
    settings = dict(iteration="I-117", status="prepared; no controlled episode yet",
                    git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                    ground="infinite level plane z=0; DART/ODE", simulator="Gazebo Harmonic/DART",
                    controller_parameters=asdict(OffroadParams(mode="hardware", rolling_allocation="least_squares", track_contact_point=False)),
                    control_dt_s=DT, physics_dt_s=.001, horizon_s=HORIZON, final_window_s=2.,
                    limits=LIMITS, strict_less_than=True, design_bounds=DESIGN_BOUNDS,
                    operating_bounds=BOUNDS, anchor_phase_rad=ANCHOR_PHASE,
                    anchor_policy="Fixed -1 rad ordinary equilibrium and shaft-row gain across all starts, matching I114; physical shaft phase is varied independently",
                    nominal_joint_policy="Initialize bookkeeping to each requested physical joint vector after observer reset; material shell errors excluded and shaft error uses native rolling relation",
                    initial_orientation="R_nominal @ Ry(pitch) @ Rx(roll)",
                    initial_rate_frame="roll rate about perturbed body x, qvel[3]; all other velocities zero",
                    reset_policy="Native Gazebo reset includes 1us physical step; save requested and returned states separately; include production observer-reset transient",
                    reset_velocity_validation=RESET_VELOCITY_LIMITS,
                    reset_validation_revision="I117 rate stage02: replace mixed-unit maxabs qvel<.001 assertion with separate linear/body-angular/internal-joint checks; physical reset and controller unchanged",
                    failure_policy="Stop only body/fork contact, tilt>70deg or nonfinite state; no XY distance early-stop",
                    nominal_supports=nominal, configuration=config,
                    inputs=[binding(cache_path), binding(model_path)], source_bindings=source_bindings,
                    plugin_bindings=[binding(p) for p in sorted((ROOT / "build/gazebo").glob("*.so"))],
                    planned_unique_cases=468, planned_tilt_cases=324, planned_rate_grid_positions=162,
                    overlapping_zero_rate_cases=18,
                    execution_order="Four nominal holds first. Root reviews them before other trials; rate grid only after tilt grid review.")
    write(out / "protocol.json", settings)
    write(out / "cases.json", dict(iteration="I-117", cases=list(cases.values())))
    write(out / "static_initialization_audit.json", dict(
        passed=True, cases=len(cases), geometry_only=True, new_controlled_episodes=0,
        minimum_clearance_m=min(c["geometry"]["minimum_requested_clearance_m"] for c in cases.values()),
        exposed_family_counts={f: sum(f in c["geometry"]["exposed_geometric_families"] for c in cases.values()) for f in FAMILIES}))
    print(json.dumps(dict(status="prepared", campaign=str(out), cases=len(cases),
                         nominal_case_ids=[c["case_id"] for c in cases.values() if c["nominal"]])), flush=True)


def verify_bindings(campaign):
    protocol = json.loads((campaign / "protocol.json").read_text())
    for row in protocol["source_bindings"]:
        path = Path(__file__).resolve() if row["path"] == "scripts/run-recovery-region.py" else ROOT / row["path"]
        assert sha(path) == row["sha256"], f"Bound source changed: {path}"
    for row in protocol["inputs"] + protocol["plugin_bindings"]:
        assert sha(ROOT / row["path"]) == row["sha256"], f"Bound input changed: {row['path']}"
    assert sha(campaign / "historical_control_schedule.npz") == protocol["inputs"][0]["sha256"]
    return protocol


def summarize(case, log, failure, horizon, wall_time, initialization):
    times = log["time_s"]
    finished = len(times) == round(horizon/DT)+1 and abs(times[-1]-horizon) < 1e-8
    full_window = finished and np.sum(times >= horizon-2.-1e-8) == 401
    mask = times >= horizon-2.-1e-8
    signals = dict(tilt_deg=np.rad2deg(log["tilt_rad"]),
                   goal_distance_m=np.linalg.norm(log["qpos"][:, :2], axis=1),
                   xy_speed_m_s=np.linalg.norm(log["qvel"][:, :2], axis=1),
                   angular_speed_rad_s=np.linalg.norm(log["qvel"][:, 3:6], axis=1))
    maxima = {key: float(value[mask].max()) if mask.any() else None for key, value in signals.items()}
    criteria = {key: bool(full_window and maxima[key] < threshold) for key, threshold in LIMITS.items()}
    if failure == "nonfinite state":
        outcome = "invalid_incomplete"
    elif failure:
        outcome = "fallen"
    elif not finished:
        outcome = "invalid_incomplete"
    else:
        outcome = "settled" if all(criteria.values()) else "upright_unsettled"
    good = np.logical_and.reduce([signals[key] < LIMITS[key] for key in LIMITS])
    sustained = np.logical_and.accumulate(good[::-1])[::-1]
    indices = np.flatnonzero(sustained)
    settling_time = float(times[indices[0]]) if finished and len(indices) and times[indices[0]] <= horizon-2.+1e-8 else None
    held = log["command_held_after_row"]
    truth = log["truth_support_loads_N"]
    est = log["estimated_support_loads_N"]
    truth_labels = np.where(truth.sum(axis=1)>.05, truth.argmax(axis=1), 4)
    est_labels = np.where(est.sum(axis=1)>.05, est.argmax(axis=1), 4)
    return dict(iteration="I-117", case=case, case_id=case["case_id"], status="completed" if finished else "stopped",
                outcome=outcome, classification=outcome, completed=finished, horizon_s=horizon,
                physical_end_s=float(times[-1]), recorded_rows=len(times), reference_xy_m=[0., 0.],
                final_window_s=[horizon-2., horizon], final_window_rows=int(mask.sum()),
                final_window_complete=full_window, final_window_metrics=maxima,
                criteria=criteria, limits=LIMITS, strict_less_than=True,
                fall_reason=failure, settling_time_s=settling_time,
                peak_metrics={key: float(value.max()) for key, value in signals.items()},
                input_limit_time_s=(DT*np.sum((abs(log["applied"]) >= BOUNDS-1e-12) & held[:, None], axis=0)),
                saturated_requested_time_s=(DT*np.sum((abs(log["requested"]) > BOUNDS+1e-12) & held[:, None], axis=0)),
                physical_dominant_changes=int(np.sum(truth_labels[1:] != truth_labels[:-1])),
                inferred_dominant_changes=int(np.sum(est_labels[1:] != est_labels[:-1])),
                contact_dominant_agreement=float(np.mean(truth_labels == est_labels)),
                wall_time_s=wall_time, initialization=initialization,
                scope="One finite-time simulated recovery trial, not nonlinear ROA certification")


def run_case(campaign, case_id):
    campaign = campaign.resolve()
    protocol = verify_bindings(campaign)
    matches = [c for c in json.loads((campaign / "cases.json").read_text())["cases"] if c["case_id"] == case_id]
    assert len(matches) == 1
    case = matches[0]
    out = campaign / "cases" / case_id
    out.mkdir(parents=True, exist_ok=False)
    write(out / "registered_before_setup.json", dict(iteration="I-117", case=case,
          source_sha256=sha(__file__), protocol_sha256=sha(campaign/"protocol.json"),
          cases_manifest_sha256=sha(campaign/"cases.json"), pid=os.getpid(),
          note="Ground presses/resets in constructor are setup; controlled episode begins at the recorded initial state"))
    begun = time.monotonic()
    physical = None
    rows = []
    initialization = None
    try:
        from spherical_wheel.gazebo.experiments import GazeboWorkspace
        from spherical_wheel.offroad_control import OffroadController, OffroadParams
        from spherical_wheel.contact_sensing import measure_contact
        from spherical_wheel.terrain import Terrain
        workspace = GazeboWorkspace(config=protocol["configuration"], directory=out/"workspace",
                                    seed_cache=campaign/"historical_control_schedule.npz", ground="plane")
        assert workspace.design.metadata["cache_loaded"]
        assert sha(workspace.cache_path) == protocol["inputs"][0]["sha256"]
        physical = workspace.plant(Terrain(name="flat"))
        mirror = workspace.mirror()
        for plant in (workspace.design.designer, physical, mirror):
            np.testing.assert_array_equal(plant.bounds, DESIGN_BOUNDS)
        physical.bounds[3:] = mirror.bounds[3:] = .6
        np.testing.assert_array_equal(workspace.design.designer.bounds, DESIGN_BOUNDS)
        requested_qpos = np.asarray(case["initial_qpos"])
        requested_qvel = np.asarray(case["initial_qvel"])
        physical.reset(qpos=requested_qpos, qvel=requested_qvel)
        mirror.follow(physical)
        controller = OffroadController(mirror, workspace.design,
                                      OffroadParams(**protocol["controller_parameters"]),
                                      phase=ANCHOR_PHASE, record_diagnostics=True)
        controller.nominal_joints = requested_qpos[7:10].copy()
        initial_truth = measure_contact(physical)
        reset_velocity_error = physical.data.qvel-requested_qvel
        reset_velocity_metrics = dict(
            linear_norm_m_s=float(np.linalg.norm(reset_velocity_error[:3])),
            body_angular_norm_rad_s=float(np.linalg.norm(reset_velocity_error[3:6])),
            internal_joint_max_abs_rad_s=float(np.max(abs(reset_velocity_error[6:]))))
        initialization = dict(requested_qpos=requested_qpos, requested_qvel=requested_qvel,
                              actual_qpos=physical.data.qpos.copy(), actual_qvel=physical.data.qvel.copy(),
                              qpos_max_abs_reset_error=float(np.max(abs(physical.data.qpos-requested_qpos))),
                              qvel_max_abs_reset_error=float(np.max(abs(physical.data.qvel-requested_qvel))),
                              reset_velocity_metrics=reset_velocity_metrics,
                              reset_velocity_limits=RESET_VELOCITY_LIMITS,
                              physical_loads_N=initial_truth["loads_N"],
                              ground_check=physical.ground_check,
                              observer_initial_generalized=controller.observer.generalized.copy(),
                              ordinary_phase_rad=controller.ordinary["phase"],
                              actual_nominal_joints=controller.nominal_joints.copy(),
                              native_reset_microstep_s=1e-6,
                              requested_geometry=case["geometry"])
        assert np.max(abs(physical.data.qpos-requested_qpos)) < 1e-5
        assert all(reset_velocity_metrics[k] < bound for k, bound in RESET_VELOCITY_LIMITS.items()), reset_velocity_metrics
        assert not physical.balance_failed
        write(out / "initialized_before_control.json", initialization)
        failure = None
        for index in range(round(HORIZON/DT)+1):
            mirror.follow(physical)
            assert mirror.ground is None and mirror.terrain is None and mirror.data.ncon == 0
            np.testing.assert_array_equal(mirror.last_input, physical.last_input)
            applied, info = controller.command(np.zeros(2), np.zeros(2), np.zeros(2))
            snapshot = physical.snapshot()
            truth = measure_contact(physical)
            rows.append(dict(time_s=float(physical.data.time), qpos=physical.data.qpos.copy(),
                             qvel=physical.data.qvel.copy(), tilt_rad=snapshot["tilt_rad"],
                             applied=applied.copy(), requested=info["requested"].copy(),
                             previous_applied=physical.last_input.copy(), input_bounds=physical.bounds.copy(),
                             command_held_after_row=False, reference_xy=np.zeros(2),
                             truth_support_loads_N=np.array([truth["loads_N"][f] for f in FAMILIES]),
                             estimated_support_loads_N=info["estimated_support_loads_N"].copy(),
                             truth_contact_point_m=truth["point_m"].copy(),
                             estimated_contact_point_m=info["estimated_contact_point_m"].copy(),
                             balance_failed=bool(snapshot["balance_failed"]), fork_load_N=truth["fork_load_N"],
                             observer_wrench=np.r_[controller.observer.wrench()],
                             estimated_normal=info["estimate"]["normal"].copy(),
                             sync_weights=info["sync_weights"].copy(),
                             body_angular_world_rad_s=physical.data.xmat[physical.fork_id].reshape(3,3) @ physical.data.qvel[3:6]))
            if not (np.isfinite(physical.data.qpos).all() and np.isfinite(physical.data.qvel).all()):
                failure = "nonfinite state"
            elif snapshot["balance_failed"]:
                failure = "fork or platform touched ground"
            elif snapshot["tilt_rad"] > np.deg2rad(70):
                failure = "tilt exceeded 70 degrees"
            if failure or index == round(HORIZON/DT):
                break
            rows[-1]["command_held_after_row"] = True
            physical.step(applied)
            controller.after_step()
        log = {key: np.asarray([row[key] for row in rows]) for key in rows[0]}
        np.testing.assert_allclose(log["time_s"], np.arange(len(rows))*DT, atol=1e-8, rtol=0)
        np.testing.assert_array_equal(log["previous_applied"][1:], log["applied"][:-1])
        np.testing.assert_array_equal(log["applied"], np.clip(log["requested"], -BOUNDS, BOUNDS))
        assert not log["command_held_after_row"][-1]
        np.savez_compressed(out / "rollout.npz", **log)
        summary = summarize(case, log, failure, HORIZON, time.monotonic()-begun, initialization)
        write(out / "summary.json", summary)
        write(out / "artifact_manifest.json", dict(files=[binding(out/name) for name in (
            "registered_before_setup.json", "initialized_before_control.json", "rollout.npz", "summary.json")],
            source_sha256=sha(__file__), protocol_sha256=sha(campaign/"protocol.json")))
        print(json.dumps(safe(dict(case_id=case_id, outcome=summary["outcome"], end_s=summary["physical_end_s"],
                                   final_window_metrics=summary["final_window_metrics"], wall_time_s=summary["wall_time_s"]))), flush=True)
    except Exception as error:
        if rows:
            np.savez_compressed(out / "partial_rollout.npz",
                                **{key: np.asarray([row[key] for row in rows]) for key in rows[0]})
        write(out / "error.json", dict(iteration="I-117", case=case, outcome="invalid_incomplete",
              error=repr(error), traceback=traceback.format_exc(), partial_rows=len(rows), initialization=initialization))
        raise
    finally:
        if physical is not None:
            physical.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    prep = commands.add_parser("prepare")
    prep.add_argument("--output", type=Path, required=True)
    prep.add_argument("--cache", type=Path, default=DEFAULT_CACHE)
    worker = commands.add_parser("worker")
    worker.add_argument("--campaign", type=Path, required=True)
    worker.add_argument("--case", required=True)
    args = parser.parse_args()
    if args.action == "prepare":
        prepare(args.output, args.cache)
    else:
        run_case(args.campaign, args.case)


if __name__ == "__main__":
    main()
