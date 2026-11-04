"""Plan arm-only placement on a freshly observed depth support plane."""

import argparse
from contextlib import ExitStack
from arm_only_timing import Timings
import importlib.util
import json
import time
from pathlib import Path

import numpy as np

from arm_only_plan_grasp import scene_points, collision_check, collision_model
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("table_estimator",
    HERE.parents[1] / "skills/place_skill/scripts/estimate_table.py")
table_estimator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(table_estimator)


def depth_support_mask(points, valid):
    region = (valid & (np.abs(points[..., 0]) < .35)
              & (points[..., 1] > .15) & (points[..., 1] < .65)
              & (points[..., 2] > -.35) & (points[..., 2] < .35))
    cloud = points[region]
    if len(cloud) < 300:
        raise RuntimeError("insufficient depth on the placement side; move the support into view/reach")
    rng = np.random.default_rng(0)
    sample = cloud[rng.choice(len(cloud), min(6000, len(cloud)), replace=False)]
    best, best_count = None, 0
    for _ in range(200):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-10:
            continue
        normal /= length
        if abs(normal[2]) < np.cos(np.deg2rad(5)):
            continue
        inliers = np.abs((sample - a) @ normal) <= .005
        if inliers.sum() > best_count:
            best, best_count = (a, normal), int(inliers.sum())
    if best is None or best_count < max(300, .15 * len(sample)):
        raise RuntimeError("no sufficiently observed near-horizontal depth support plane")
    a, normal = best
    return region & (np.abs((points - a) @ normal) <= .005)


def supported_candidates(scene, grasp):
    extents = np.asarray(grasp["object_extent_base_m"], dtype=float)
    if extents.shape != (3,) or not np.isfinite(extents).all() or np.any(extents <= .008) or extents.max() > .06:
        raise ValueError("automatic placement supports rigid objects of 8–60mm only")
    if str(scene["object_name"]) != "depth_table":
        raise ValueError("placement requires a fresh depth-table observation")
    points, valid, _ = scene_points(scene)
    mask = depth_support_mask(points, valid)
    # The arm base is fixed and level in this arm-only workflow. Dog motion or
    # a tilted mounting requires measured gravity and a new camera transform.
    analysis = table_estimator.estimate_table(points[valid], mask[valid], [0, 0, 1],
        footprint_radius=float(np.linalg.norm(extents) / 2),
        object_height=float(extents[2] + .10), max_tilt_degrees=5., plane_tolerance=.005)
    candidates = np.asarray(analysis["candidate_centers_base_m"], dtype=float).reshape(-1, 3)
    if not len(candidates):
        raise RuntimeError("no fully observed empty tabletop patch supports the held object")
    # Restrict this workflow to the placement side; IK decides actual reach.
    candidates = candidates[(candidates[:, 1] > .15) & (candidates[:, 1] < .65)
                            & (np.abs(candidates[:, 0]) < .35)]
    if not len(candidates):
        raise RuntimeError("no supported tabletop patch on the placement side")
    order = np.argsort(np.linalg.norm(candidates[:, :2] - [.02, .35], axis=1))
    selected = []
    for point in candidates[order]:
        if all(np.linalg.norm(point[:2] - other[:2]) >= .025 for other in selected):
            selected.append(point)
        if len(selected) == 30:
            break
    return np.asarray(selected), analysis, points, valid, extents


def held_transform(model, names, grasp):
    q = np.asarray(grasp["grasp_joints_rad"], dtype=float)
    top = np.asarray(grasp["object_top_base_m"], dtype=float)
    if q.shape != (6,) or top.shape != (3,) or not np.isfinite(np.r_[q, top]).all():
        raise ValueError("original grasp transform is missing or invalid")
    model.update_cfg(dict(zip(names, q)))
    flange = model.get_transform("piper_flange_link", "piper_base_link")
    center = top - [0, 0, grasp["object_extent_base_m"][2] / 2]
    return flange[:3, :3].T @ (center - flange[:3, 3]), flange[:3, :3].T.copy()


def placement_solutions(model, names, observation, point, normal, extents, attachment, *, empty_run=False):
    """Search bounded tilt poses, preserving the original rigid grasp transform."""
    offset, attached_rotation = attachment
    lower = np.array([model.joint_map[n].limit.lower for n in names]) + np.deg2rad(1)
    upper = np.array([model.joint_map[n].limit.upper for n in names]) - np.deg2rad(1)
    radial = float(np.arctan2(point[1], point[0]))
    tilts = (10., 20., 30.) if empty_run else (30., 45., 60., 75.)
    orientations = [(0., 0.)] + [
        (tilt, yaw) for tilt in tilts for yaw in (radial, radial + np.pi)]
    for tilt, yaw in orientations:
        rotation = Rotation.from_euler("xyz", [np.pi, np.deg2rad(tilt), yaw]).as_matrix()
        object_rotation = rotation @ attached_rotation
        half_height = float(np.abs(normal @ object_rotation) @ (extents / 2))
        center = point + normal * (half_height + .04)
        targets = {}
        seed = observation.copy()
        for phase, rise in (("pregrasp", .05), ("grasp", 0.)):
            position = center + normal * rise - rotation @ offset

            def residual(q):
                model.update_cfg(dict(zip(names, q)))
                actual = model.get_transform("piper_flange_link", "piper_base_link")
                return np.r_[actual[:3, 3] - position,
                             Rotation.from_matrix(rotation.T @ actual[:3, :3]).as_rotvec()]

            result = least_squares(residual, np.clip(seed, lower + 1e-6, upper - 1e-6),
                                   bounds=(lower, upper), max_nfev=180)
            error = residual(result.x)
            if np.linalg.norm(error[:3]) > .002 or np.linalg.norm(error[3:]) > .02:
                break
            targets[phase] = result.x
            seed = result.x
        if len(targets) == 2:
            tcp = center - rotation @ offset + rotation @ np.array([0, 0, .1358])
            yield targets, dict(object_center=center, object_rotation=object_rotation,
                                tilt_degrees=tilt, tcp=tcp, half_height=half_height)


def plan_capture(capture, grasp_path, output, *, empty_run=False):
    from demo import DEFAULT_URDF, DEFAULT_POSES, PROFILES, load_model

    timing = Timings(output)
    grasp = json.loads(Path(grasp_path).read_text())
    with np.load(capture, allow_pickle=False) as scene:
        age = time.time() - float(scene["captured_at"])
        if not np.isfinite(age) or not 0 <= age <= 60:
            raise RuntimeError("table observation is stale; capture again")
        observation = np.asarray(scene["joints_rad"], dtype=float)
        expected = np.deg2rad(PROFILES["place"]["joint_degrees"])
        if observation.shape != (6,) or not np.isfinite(observation).all() or np.max(np.abs(observation - expected)) > np.deg2rad(3):
            raise RuntimeError("table capture is not at the place observation pose")
        with timing.stage("table_support_candidates"):
            candidates, analysis, points, valid, extents = supported_candidates(scene, grasp)
        if empty_run:
            candidates = candidates[:5]
        with timing.stage("model_load"):
            model, _, _ = load_model(DEFAULT_URDF, DEFAULT_POSES)
            attachment = held_transform(model, PROFILES["joint_names"], grasp)
        opening = max(float(grasp["gripper_open_m"]), float(grasp["grip_max_width_m"]) + .015)
        if not np.isfinite(opening) or opening > .095:
            raise RuntimeError("held object leaves no checked gripper opening margin")
        failures = []
        reachable = 0
        with ExitStack() as stack:
            with timing.stage("collision_model_load"):
                collision_scene = stack.enter_context(collision_model(DEFAULT_URDF))
            for point in candidates:
                geometry = dict(center_xy=point[:2], table_z=float(point[2]),
                    top_z=float(point[2] + np.linalg.norm(extents) + .1), height=float(extents[2]),
                    width=float(grasp["expected_width_m"]), extents=extents.copy(),
                    release_clearance=.04, normal=np.asarray(analysis["plane"]["normal"]),
                    points=points, valid=valid, mask=np.zeros(valid.shape, dtype=bool))
                solution = None
                solutions = placement_solutions(model, PROFILES["joint_names"], observation,
                    point, geometry["normal"], extents, attachment, empty_run=empty_run)
                while True:
                    with timing.stage("place_ik"):
                        solution_pair = next(solutions, None)
                    if solution_pair is None:
                        break
                    targets, pose = solution_pair
                    reachable += 1
                    geometry.update(object_center=pose["object_center"], object_rotation=pose["object_rotation"])
                    try:
                        with timing.stage("place_collision_checks"):
                            checks = collision_check(DEFAULT_URDF, observation, targets, geometry,
                                                     opening, placement=True, collision_scene=collision_scene)
                    except RuntimeError as error:
                        failures.append(str(error))
                        continue
                    solution = targets, pose, checks
                    break
                if solution is None:
                    continue
                targets, pose, checks = solution
                plan = dict(mode="arm_only_observed_table_place", source="fresh_depth_table_rgbd", empty_run=empty_run,
                    captured_at=float(scene["captured_at"]), capture_path=str(Path(capture).resolve()),
                    grasp_plan=str(Path(grasp_path).resolve()), table_analysis=analysis,
                    table_top_base_z_m=float(point[2]), support_point_base_m=point.tolist(),
                    place_point_base_m=pose["tcp"].tolist(),
                    release_tilt_degrees=pose["tilt_degrees"],
                    release_object_center_base_m=pose["object_center"].tolist(),
                    release_object_rotation=pose["object_rotation"].tolist(),
                    object_extent_base_m=extents.tolist(), release_bottom_clearance_m=.04,
                    observation_joints_rad=observation.tolist(),
                    preplace_joints_rad=targets["pregrasp"].tolist(),
                    release_joints_rad=targets["grasp"].tolist(),
                    gripper_open_m=opening,
                    grip_min_width_m=grasp["grip_min_width_m"], grip_max_width_m=grasp["grip_max_width_m"],
                    collision_checks=checks)
                # Candidate lists are perception diagnostics, not executable targets.
                plan["table_analysis"] = {k: v for k, v in analysis.items() if k != "candidate_centers_base_m"}
                Path(output).write_text(json.dumps(plan, ensure_ascii=False, indent=2, allow_nan=False))
                from arm_only_events import emit
                emit('plan', action='place', plan=plan)
                print(json.dumps(plan, ensure_ascii=False, indent=2, allow_nan=False), flush=True)
                return plan
    bounds = np.round([candidates.min(axis=0), candidates.max(axis=0)], 3).tolist()
    raise RuntimeError(f"placement support found: {len(candidates)} candidates, xyz bounds={bounds} m; "
                       f"{reachable} reachable preplace/release pairs, none passed the complete plan. "
                       f"Last reason: {failures[-1] if failures else 'no reachable tilted preplace/release pair'}")


def validate_place_plan(plan, max_age=120.):
    age = time.time() - float(plan["captured_at"])
    if plan.get("mode") != "arm_only_observed_table_place" or plan.get("source") != "fresh_depth_table_rgbd":
        raise ValueError("placement requires a newly observed tabletop plan; fixed points are not accepted")
    if not np.isfinite(age) or not 0 <= age <= max_age:
        raise RuntimeError("table observation expired; keep holding and capture/plan again")
    if [c["phase"] for c in plan.get("collision_checks", [])] != [
            "observe_pre", "pre_release", "released_retreat", "retract", "untwist", "home"]:
        raise ValueError("placement trajectory checks are incomplete")
    for key in ("observation_joints_rad", "preplace_joints_rad", "release_joints_rad"):
        q = np.asarray(plan[key], dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("invalid placement joints")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--grasp-plan", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--empty-run", action="store_true")
    args = parser.parse_args()
    plan_capture(args.capture, args.grasp_plan, args.output, empty_run=args.empty_run)


if __name__ == "__main__":
    main()
