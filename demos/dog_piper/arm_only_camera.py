"""Lightweight camera transforms; share the existing hand-eye calibration source."""
import ast
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


@lru_cache(maxsize=1)
def flange_to_camera():
    source = Path(__file__).resolve().parents[2] / 'skills/grab_skill/sam3/realsense-sam.py'
    tree = ast.parse(source.read_text())
    values = next(ast.literal_eval(node.value) for node in tree.body
                  if isinstance(node, ast.Assign) and any(isinstance(target, ast.Name)
                     and target.id == 'J6_TO_CAMERA' for target in node.targets))
    values = np.asarray(values, dtype=float)
    if values.shape != (7,) or not np.isfinite(values).all():
        raise ValueError('invalid hand-eye calibration')
    transform = np.eye(4)
    transform[:3, 3] = values[:3]
    transform[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
    return transform


def flange_transform(pose):
    pose = np.asarray(pose, dtype=float)
    if pose.shape != (6,) or not np.isfinite(pose).all():
        raise ValueError('six finite flange pose values required')
    transform = np.eye(4)
    transform[:3, 3] = pose[:3]
    transform[:3, :3] = Rotation.from_euler('xyz', pose[3:]).as_matrix()
    return transform


def flange_pose_error(before, after):
    a, b = flange_transform(before), flange_transform(after)
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), float(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())
