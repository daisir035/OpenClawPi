"""Plan a fresh, top-down parallel-jaw grasp from a named SAM3 RGB-D observation.

Supports small rigid objects on a visible, near-horizontal table. Collision
checks cover the arm, inferred object envelope, table and nearby visible clutter;
the operator still establishes clearance for the fixed observation sweep.
"""

import argparse
from contextlib import contextmanager, nullcontext
from arm_only_timing import Timings
import json
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def scene_points(scene):
    depth = np.asarray(scene["depth_m"], dtype=float)
    mask = np.asarray(scene["mask"], dtype=bool)
    rgb = np.asarray(scene["rgb"])
    intr = np.asarray(scene["intrinsics"], dtype=float)
    transform = np.asarray(scene["T_camera"], dtype=float)
    if depth.ndim != 2 or mask.shape != depth.shape or rgb.shape != (*depth.shape, 3):
        raise ValueError("RGB, mask and aligned depth shapes must match")
    if intr.shape != (4,) or not np.isfinite(intr).all() or np.any(intr[:2] <= 0):
        raise ValueError("invalid camera intrinsics")
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError("invalid camera transform")
    valid = np.isfinite(depth) & (depth > .05) & (depth < 1.5)
    if mask.sum() < 100 or (mask & valid).sum() < max(100, .7 * mask.sum()):
        raise RuntimeError("target has insufficient valid depth")
    y, x = np.indices(depth.shape)
    fx, fy, cx, cy = intr
    camera = np.stack(((x - cx) * depth / fx, (y - cy) * depth / fy,
                       depth, np.ones_like(depth)), axis=-1)
    return (camera @ transform.T)[..., :3], valid, mask


def estimate_geometry(scene):
    points, valid, mask = scene_points(scene)
    object_points = points[mask & valid]
    top_z = float(np.quantile(object_points[:, 2], .85))
    top_points = object_points[object_points[:, 2] > top_z - .006]
    if len(top_points) < 100:
        raise RuntimeError("target has no sufficiently observed top surface")
    center_xy = np.median(top_points[:, :2], axis=0)
    y, x = np.where(mask)
    yy, xx = np.indices(mask.shape)
    border = ((xx >= x.min() - 70) & (xx <= x.max() + 70)
              & (yy >= y.min() - 70) & (yy <= y.max() + 70)
              & ~binary_dilation(mask, iterations=4) & valid)
    candidates = points[border]
    candidates = candidates[(candidates[:, 2] < top_z - .008)
                            & (candidates[:, 2] > top_z - .12)]
    if len(candidates) < 200:
        raise RuntimeError("no observed support plane around target")
    # Fit support separately from the SAM mask; object dimensions are measured anew.
    rng = np.random.default_rng(42)
    sampled = candidates[rng.choice(len(candidates), min(6000, len(candidates)), replace=False)]
    best = None
    for _ in range(160):
        a, b, c = sampled[rng.choice(len(sampled), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        normal /= length
        if abs(normal[2]) < np.cos(np.deg2rad(5)):
            continue
        inliers = np.abs((sampled - a) @ normal) < .004
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < max(200, .35 * len(sampled)):
        raise RuntimeError("support plane is not sufficiently observed or horizontal")
    support = sampled[best]
    centroid = support.mean(axis=0)
    _, _, vh = np.linalg.svd(support - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] < 0:
        normal *= -1
    if normal[2] < np.cos(np.deg2rad(5)):
        raise RuntimeError("table tilt exceeds supported top-down grasp range")
    table_z = float(centroid[2] - np.dot(normal[:2], center_xy - centroid[:2]) / normal[2])
    height = top_z - table_z
    if not .01 <= height <= .08:
        raise RuntimeError(f"object height {height:.3f}m is outside supported 1–8cm range")
    xy = top_points[:, :2]
    values, vectors = np.linalg.eigh(np.cov(xy.T))
    major = vectors[:, -1]
    yaw = float(np.arctan2(major[1], major[0])) if values[-1] > 1.3 * max(values[0], 1e-8) else 0.0
    axes = Rotation.from_euler("z", yaw).as_matrix()[:2, :2]
    local = (object_points[:, :2] - center_xy) @ axes
    spans = np.quantile(local, .99, axis=0) - np.quantile(local, .01, axis=0)
    width = float(spans[1])
    if not .008 <= width <= .065 or spans.max() > .10:
        raise RuntimeError(f"object footprint {spans.tolist()}m does not fit the supported gripper envelope")
    world_spans = np.quantile(object_points[:, :2], .99, axis=0) - np.quantile(object_points[:, :2], .01, axis=0)
    # Occluded faces are not reconstructed; restrict use to simple rigid objects.
    extents = np.r_[world_spans + .006, height]
    return dict(center_xy=center_xy, top_z=top_z, table_z=table_z, height=height,
                yaw=yaw, width=width, extents=extents, normal=normal,
                plane_centroid=centroid, plane_points=len(support), points=points,
                valid=valid, mask=mask)


def solve_targets(model, names, observation, geometry):
    lower = np.array([model.joint_map[n].limit.lower for n in names])
    upper = np.array([model.joint_map[n].limit.upper for n in names])
    solutions = []
    for yaw in (geometry["yaw"], geometry["yaw"] + np.pi, geometry["yaw"] - np.pi):
        rotation = Rotation.from_euler("xyz", [np.pi, 0, yaw]).as_matrix()
        targets = {}
        for phase, height in (("pregrasp", geometry["top_z"] + .05),
                              ("grasp", geometry["top_z"] - .0025)):
            position = np.r_[geometry["center_xy"], height] - rotation @ np.array([0, 0, .1358])

            def residual(q):
                model.update_cfg(dict(zip(names, q)))
                actual = model.get_transform("piper_flange_link", "piper_base_link")
                return np.r_[actual[:3, 3] - position,
                             Rotation.from_matrix(rotation.T @ actual[:3, :3]).as_rotvec()]

            result = least_squares(residual, np.clip(observation, lower + 1e-5, upper - 1e-5),
                                   bounds=(lower, upper), max_nfev=300)
            error = residual(result.x)
            if (np.linalg.norm(error[:3]) > .002 or np.linalg.norm(error[3:]) > .02
                    or np.min(np.minimum(result.x - lower, upper - result.x)) < np.deg2rad(1)):
                break
            targets[phase] = result.x
        if len(targets) == 2:
            solutions.append((float(np.linalg.norm(targets["pregrasp"] - observation)), targets))
    if not solutions:
        raise RuntimeError("current object has no reachable pregrasp/grasp pair; reposition and observe again")
    return min(solutions, key=lambda pair: pair[0])[1]


@contextmanager
def collision_model(urdf_path):
    """Own a private physics connection and reuse only its immutable arm model."""
    import pybullet as p

    root = ET.parse(urdf_path).getroot()
    for child in list(root):
        if child.tag == "link" and (not child.get("name", "").startswith("piper_") or child.get("name") == "piper_gripper_link"):
            root.remove(child)
        if child.tag == "joint" and (not child.get("name", "").startswith("piper_") or child.get("name") in ("piper_mount_joint", "piper_gripper")):
            root.remove(child)
    for mesh in root.findall(".//mesh"):
        mesh.set("filename", str((urdf_path.parent / mesh.get("filename")).resolve()))
    client = p.connect(p.DIRECT)
    try:
        with tempfile.NamedTemporaryFile(suffix=".urdf") as handle:
            ET.ElementTree(root).write(handle.name)
            arm = p.loadURDF(handle.name, useFixedBase=True,
                flags=p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT,
                physicsClientId=client)
        yield client, arm
    finally:
        p.disconnect(client)


def collision_check(urdf_path, observation, targets, geometry, open_width, *, placement=False,
                    reuse_return_checks=True, collision_scene=None):
    import pybullet as p

    context = collision_model(urdf_path) if collision_scene is None else nullcontext(collision_scene)
    with context as (client, arm):
        try:
            return _check_collision_scene(p, client, arm, observation, targets, geometry,
                                          open_width, placement, reuse_return_checks)
        finally:
            # Candidate bodies never survive a failure or leak into the next candidate.
            for index in range(p.getNumBodies(physicsClientId=client) - 1, -1, -1):
                body = p.getBodyUniqueId(index, physicsClientId=client)
                if body != arm:
                    p.removeBody(body, physicsClientId=client)


def _check_collision_scene(p, client, arm, observation, targets, geometry, open_width,
                           placement, reuse_return_checks):
    checks = []
    xy = geometry["center_xy"]
    normal = geometry["normal"]
    axis = np.cross([0., 0., 1.], normal)
    table_rotation = (Rotation.identity() if np.linalg.norm(axis) < 1e-10 else
                      Rotation.from_rotvec(axis / np.linalg.norm(axis) * np.arccos(np.clip(normal[2], -1, 1))))
    table = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.4, .3, .02], physicsClientId=client),
                             basePosition=np.r_[xy, geometry["table_z"]] - normal * .02,
                             baseOrientation=table_rotation.as_quat(), physicsClientId=client)
    object_center = np.r_[xy, geometry["table_z"] + geometry["height"] / 2 +
                          (geometry["release_clearance"] if placement else 0)]
    object_center = np.asarray(geometry.get("object_center", object_center))
    object_rotation = np.asarray(geometry.get("object_rotation", np.eye(3)))
    object_quaternion = Rotation.from_matrix(object_rotation).as_quat()
    obj = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=(geometry["extents"] / 2).tolist(), physicsClientId=client),
                           basePosition=object_center, baseOrientation=object_quaternion, physicsClientId=client)
    # Nearby visible clutter is occupied, including cables above the support.
    points = geometry["points"]
    object_region = binary_dilation(geometry["mask"], iterations=5)
    clutter = points[geometry["valid"] & ~object_region]
    # RGB/depth edge misalignment can leave target side pixels outside its
    # SAM mask. The measured target envelope is attached, not static clutter.
    inside_target = ((np.abs(clutter[:, :2] - xy) <= geometry["extents"][:2] / 2 + .008).all(axis=1)
                     & (clutter[:, 2] >= geometry["table_z"] - .004)
                     & (clutter[:, 2] <= geometry["top_z"] + .004))
    clutter = clutter[~inside_target]
    clutter = clutter[(np.max(np.abs(clutter[:, :2] - xy), axis=1) < .16)
                      & (clutter[:, 2] > geometry["table_z"] + .008)
                      & (clutter[:, 2] < geometry["top_z"] + .12)]
    voxels = np.unique(np.floor(clutter / .012).astype(int), axis=0)
    if len(voxels) > 2000:
        raise RuntimeError("too much nearby clutter for this grasp")
    obstacles = []
    if len(voxels):
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.008] * 3, physicsClientId=client)
        obstacles = [p.createMultiBody(0, shape, basePosition=((v + .5) * .012).tolist(), physicsClientId=client) for v in voxels]
    for i, q in enumerate(targets["grasp"]):
        p.resetJointState(arm, i, float(q), physicsClientId=client)
    link = p.getLinkState(arm, 6, computeForwardKinematics=True, physicsClientId=client)
    grasp_rotation = Rotation.from_quat(link[5]).as_matrix()
    attached_offset = grasp_rotation.T @ (object_center - np.asarray(link[4]))

    fingers = (8, 9)

    def check_configuration(q, carrying, name="feedback", static_clearance=None):
        q = np.asarray(q, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise RuntimeError("invalid joints for collision check")
        for i, value in enumerate(q):
            p.resetJointState(arm, i, float(value), physicsClientId=client)
        half_width = geometry["width"] / 2 if carrying else open_width / 2
        p.resetJointState(arm, 8, half_width, physicsClientId=client)
        p.resetJointState(arm, 9, -half_width, physicsClientId=client)
        if carrying:
            link = p.getLinkState(arm, 6, computeForwardKinematics=True, physicsClientId=client)
            rotation = Rotation.from_quat(link[5]).as_matrix()
            p.resetBasePositionAndOrientation(obj, np.asarray(link[4]) + rotation @ attached_offset,
                Rotation.from_matrix(rotation @ grasp_rotation.T @ object_rotation).as_quat(), physicsClientId=client)
        else:
            p.resetBasePositionAndOrientation(obj, object_center -
                (normal * geometry["release_clearance"] if placement else np.zeros(3)), object_quaternion, physicsClientId=client)
        p.performCollisionDetection(physicsClientId=client)
        if static_clearance is None:
            table_contacts = p.getClosestPoints(arm, table, .1, physicsClientId=client)
            minimum = min([1.] + [c[8] for c in table_contacts if c[3] >= 0])
            static_clearance = min([1.] + [c[8] for c in table_contacts
                                          if c[3] >= 0 and c[3] not in fingers])
            obstacle_links = (None,)
        else:
            # Only the fingers changed on this exact reversed arm sample.
            minimum = min([static_clearance] + [c[8] for finger in fingers
                for c in p.getClosestPoints(arm, table, .1, linkIndexA=finger, physicsClientId=client)])
            obstacle_links = fingers
        if minimum < .015:
            raise RuntimeError(f"{name}: less than 15mm arm/table clearance")
        if any(c[8] < -.002 for c in p.getContactPoints(arm, arm, physicsClientId=client)):
            raise RuntimeError(f"{name}: arm self collision")
        contacts = p.getClosestPoints(arm, obj, 0, physicsClientId=client)
        if any(c[3] not in (8, 9) or not carrying for c in contacts):
            raise RuntimeError(f"{name}: unexpected object collision")
        if carrying and any(c[8] < -.003 for c in p.getClosestPoints(obj, table, 0, physicsClientId=client)):
            raise RuntimeError(f"{name}: carried object hits support")
        for obstacle in obstacles:
            arm_hit = any(p.getClosestPoints(arm, obstacle, .005, physicsClientId=client,
                **({} if link is None else {"linkIndexA": link})) for link in obstacle_links)
            object_hit = p.getClosestPoints(obj, obstacle, .005, physicsClientId=client) if carrying else []
            if arm_hit or object_hit:
                location = np.round(p.getBasePositionAndOrientation(obstacle, physicsClientId=client)[0], 3).tolist()
                raise RuntimeError(f"{name}: {'arm' if arm_hit else 'object'} intersects visible clutter at {location}")
        return minimum, static_clearance

    untwisted = observation.copy()
    untwisted[0] = 0
    stages = [("observe_pre", observation, targets["pregrasp"], False),
              ("pre_grasp", targets["pregrasp"], targets["grasp"], False),
              ("lift", targets["grasp"], targets["pregrasp"], True),
              ("retract", targets["pregrasp"], observation, True),
              ("untwist", observation, untwisted, True),
              ("home", untwisted, np.zeros(6), True)]
    if placement:
        stages = [("observe_pre", observation, targets["pregrasp"], True),
                  ("pre_release", targets["pregrasp"], targets["grasp"], True),
                  ("released_retreat", targets["grasp"], targets["pregrasp"], False),
                  ("retract", targets["pregrasp"], observation, False),
                  ("untwist", observation, untwisted, False),
                  ("home", untwisted, np.zeros(6), False)]
        # Check the whole opening sweep while the object remains at release.
        for width in np.linspace(geometry["width"], open_width, 21):
            original_width = geometry["width"]
            geometry["width"] = float(width)
            try:
                check_configuration(targets["grasp"], True, "opening")
            finally:
                geometry["width"] = original_width
    approach_samples = {}
    reverse_phases = {"released_retreat": "pre_release", "retract": "observe_pre"}
    for name, start, end, carrying in stages:
        count = max(201, int(np.ceil(np.max(np.abs(end - start)) / np.deg2rad(.5))) + 1)
        source_phase = reverse_phases.get(name) if placement and reuse_return_checks else None
        previous = approach_samples.get(source_phase, [])
        reuse = (len(previous) == count and np.array_equal(previous[0][0], end)
                 and np.array_equal(previous[-1][0], start))
        samples = (reversed(previous) if reuse else
                   (((1 - u) * start + u * end, None) for u in np.linspace(0, 1, count)))
        minimum = 1.0
        checked = []
        for q, clearance in samples:
            current, static = check_configuration(q, carrying, name, static_clearance=clearance)
            minimum = min(minimum, current)
            if placement and reuse_return_checks and name in reverse_phases.values():
                checked.append((q, static))
        if checked:
            approach_samples[name] = checked
        checks.append(dict(phase=name, samples=count, table_clearance_m=minimum,
                           reused_static_samples=count if reuse else 0))
    return checks


def plan_capture(capture, output):
    from demo import DEFAULT_URDF, DEFAULT_POSES, PROFILES, load_model

    timing = Timings(output)
    with np.load(capture, allow_pickle=False) as scene:
        with timing.stage("grasp_geometry"):
            geometry = estimate_geometry(scene)
        observation = np.asarray(scene["joints_rad"], dtype=float)
        if observation.shape != (6,) or not np.isfinite(observation).all():
            raise ValueError("invalid observed joints")
        if np.max(np.abs(observation - np.deg2rad(PROFILES["grab"]["joint_degrees"]))) > np.deg2rad(3):
            raise RuntimeError("capture was not made at the grab observation pose")
        with timing.stage("model_load"):
            model, _, _ = load_model(DEFAULT_URDF, DEFAULT_POSES)
        with timing.stage("grasp_ik"):
            targets = solve_targets(model, PROFILES["joint_names"], observation, geometry)
        opening = float(min(.09, geometry["width"] + .025))
        with timing.stage("grasp_collision_checks"):
            checks = collision_check(DEFAULT_URDF, observation, targets, geometry, opening)
        plan = dict(source="fresh_named_sam3_rgbd", object_name=str(scene["object_name"]),
            score=float(scene["score"]), captured_at=float(scene["captured_at"]), capture_path=str(Path(capture).resolve()),
            object_top_base_m=np.r_[geometry["center_xy"], geometry["top_z"]].tolist(),
            object_extent_base_m=geometry["extents"].tolist(), expected_width_m=geometry["width"],
            grip_min_width_m=max(.003, geometry["width"] * .45),
            grip_max_width_m=min(opening - .004, geometry["width"] * 1.4 + .005),
            table_top_base_z_m=geometry["table_z"], observation_joints_rad=observation.tolist(),
            pregrasp_joints_rad=targets["pregrasp"].tolist(), grasp_joints_rad=targets["grasp"].tolist(),
            gripper_open_m=opening, gripper_force_N=2., collision_checks=checks)
    Path(output).write_text(json.dumps(plan, ensure_ascii=False, indent=2))
    from arm_only_events import emit
    emit('plan', action='grab', plan=plan)
    print(json.dumps(plan, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    plan_capture(args.capture, args.output)


if __name__ == "__main__":
    main()
